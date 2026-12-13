"""Fit and compare traffic forecasters on complete, disjoint game recordings."""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

from . import response, traffic_fit
from .interaction import TrafficNet
from .interaction_data import OBS


def read_drives(paths, device, excluded=()):
    ids = set()
    rows = []
    for path in paths:
        with np.load(path) as data:
            name = str(data["recording"])
            if name in ids or name in excluded:
                raise ValueError(f"repeated recording {name}")
            ids.add(name)
            rows.append({k: torch.from_numpy(data[k]) for k in (*OBS, "valid", "truth", "follower")})
    return {k: torch.cat([r[k] for r in rows]).to(device) for k in rows[0]}, sorted(ids)


def predict(net, data, ids):
    with torch.autocast("cuda", dtype=torch.bfloat16, enabled=ids.is_cuda):
        return net(*(data[k].index_select(0, ids) for k in OBS))


def errors(net, data, ids):
    preds = predict(net, data, ids)
    target = data["truth"].index_select(0, ids)
    valid = data["valid"].index_select(0, ids)
    diff = preds - target
    residual = torch.cat((diff[..., :2] / net.time[:, None], diff[..., 2:]), -1)
    loss = F.smooth_l1_loss(residual, torch.zeros_like(residual), reduction="none", beta=.25)
    return (loss.sum(-1) * valid).sum(), valid.sum()


@torch.no_grad()
def validation(net, data, batch):
    net.eval()
    ids = torch.arange(len(data["valid"]), device=net.time.device)
    losses, counts = zip(*(errors(net, data, x) for x in ids.split(batch)))
    return (sum(losses) / sum(counts)).item()


def fit(args):
    torch.manual_seed(args.seed)
    train, trains = read_drives(args.train, args.device)
    val, vals = read_drives(args.val, args.device, trains)
    arch = dict(independent=args.independent)
    net = TrafficNet(**arch).to(args.device)
    opt = torch.optim.AdamW(net.parameters(), lr=3e-4)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.epochs)
    args.run.mkdir(parents=True, exist_ok=False)
    count = len(train["valid"])
    print("parameters", sum(p.numel() for p in net.parameters()), "train scenes", count,
          "validation scenes", len(val["valid"]), flush=True)
    best = float("inf")
    start = time.perf_counter()
    for epoch in range(1, args.epochs + 1):
        net.train()
        for ids in torch.randperm(count, device=args.device).split(args.batch):
            total, n = errors(net, train, ids)
            opt.zero_grad(set_to_none=True)
            (total / n).backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.)
            opt.step()
        schedule.step()
        score = validation(net, val, args.batch)
        print(epoch, "val", round(score, 5), "elapsed", round(time.perf_counter()-start, 2), flush=True)
        if not np.isfinite(score):
            raise ArithmeticError("nonfinite validation error")
        if score < best:
            best = score
            torch.save(dict(arch=arch, model=net.state_dict(), epoch=epoch, train=trains, val=vals,
                            epochs=args.epochs, batch=args.batch, seed=args.seed, selection_loss=score),
                       args.run / "best.pt")
    if net.time.is_cuda:
        print("peak MiB allocated/reserved", torch.cuda.max_memory_allocated() / 2**20,
              torch.cuda.max_memory_reserved() / 2**20, flush=True)
    if not args.independent:
        table = train["follower"][train["valid"][..., 3]].cpu().numpy()
        speeds = train["truth"][..., 2][train["valid"][..., 3]].cpu().numpy()
        x, y = response.tensors(np.column_stack((table, speeds[:, [0, 3]])))
        baseline = response.fit(x, y, 30, args.seed)
        torch.save(baseline.state_dict(), args.run / "following.pt")


def load(run, device):
    state = torch.load(run / "best.pt", map_location=device, weights_only=True)
    net = TrafficNet(**state["arch"]).to(device)
    net.load_state_dict(state["model"])
    return net.eval(), state


@torch.inference_mode()
def compare(data, nets, baseline, batch, path):
    valid = data["valid"]
    ids = torch.arange(len(valid), device=valid.device)
    preds = {name: torch.cat([predict(net, data, x) for x in ids.split(batch)]) for name, net in nets.items()}
    t = nets["scene"].time
    v, acc, prev, length, gap, lead, behind = data["follower"].unbind(-1)
    yaw = data["a_pose"][..., 2:]
    direction = torch.stack([yaw.cos(), yaw.sin()], -1)
    speed = v[..., None]
    pos = data["a_pose"][..., None, :2]
    xy = pos + direction * (speed * t)[..., None]
    preds["constant"] = torch.cat([xy, speed.expand_as(valid)[..., None]], -1)
    a = acc[..., None]
    u = torch.where(a < 0, torch.minimum(t, -speed / a.clamp_max(-1e-8)), t)
    xy = pos + direction * ((speed + .5*a*u)*u)[..., None]
    preds["last_accel"] = torch.cat([xy, (speed + a*t).clamp_min(0)[..., None]], -1)
    features = response.features(*(x.cpu().numpy() for x in (v, acc, prev, length, gap, lead)))
    learned = baseline(torch.as_tensor(features, device=valid.device)).float()
    truth = data["truth"]
    # Select the continuing followers only after the forecasts. IDM receives the actual
    # leader speeds over the two seconds, so its error measures conditional simulation.
    with np.load(path) as source:
        replay = source["replay"]
    continuous = torch.zeros_like(behind, dtype=torch.bool)
    idm = torch.zeros_like(truth[..., :4, 2])
    if len(replay):
        idx = torch.as_tensor(replay[:, :2], device=valid.device, dtype=torch.long)
        rows = idx[:, 0], idx[:, 1]
        continuous[rows] = True
        sim = traffic_fit.replay(replay[:, 2:], [1.])[:, 0]
        idm[rows] = torch.as_tensor(sim, dtype=idm.dtype, device=valid.device)
    result = {}
    for label, subset in {"all": torch.ones_like(v, dtype=torch.bool), "moving": v > 1.,
                          "truck_leads": behind.bool(), "closing": behind.bool() & (v > lead),
                          "continuous": continuous}.items():
        group = {}
        for j in (0, 3, 7):
            if label == "continuous" and j >= 4:
                continue
            use = subset & valid[..., j]
            if not use.any():
                continue
            row = {"n": int(use.sum())}
            for name, p in preds.items():
                err = (p[..., j, :] - truth[..., j, :])[use]
                row[name] = dict(speed_mae=err[:, 2].abs().mean().item(),
                                 displacement_m=err[:, :2].norm(dim=-1).mean().item(),
                                 speed_bias=err[:, 2].mean().item())
            if j in (0, 3):
                est = (v + learned[..., int(j == 3)]*t[j]).clamp_min(0)
                row["following"] = dict(speed_mae=(est-truth[..., j, 2])[use].abs().mean().item())
            if label == "continuous":
                diff = (idm[..., j] - truth[..., j, 2])[use]
                row["idm_recorded_leader"] = dict(speed_mae=diff.abs().mean().item(), speed_bias=diff.mean().item())
            group[str(t[j].item())] = row
        result[label] = group
    return result


def evaluate(args):
    nets, excluded = {}, set()
    for name, path in (("scene", args.run), ("independent", args.independent)):
        if path:
            net, state = load(path, args.device)
            excluded.update(state["train"] + state["val"])
            nets[name] = net
            print(name, "epoch", state["epoch"], flush=True)
    baseline = response.net(9).to(args.device)
    baseline.load_state_dict(torch.load(args.run / "following.pt", map_location=args.device, weights_only=True))
    args.out.mkdir(parents=True, exist_ok=True)
    for path in args.recordings:
        data, (drive,) = read_drives([path], args.device, excluded)
        results = compare(data, nets, baseline.eval(), args.batch, path)
        (args.out / f"{drive}.json").write_text(json.dumps(results, indent=2, allow_nan=False), encoding="utf8")
        for group, measures in results.items():
            if "2.0" in measures:
                print(drive, group, "2 s", measures["2.0"]["n"],
                      {k: round(m["speed_mae"], 4) for k, m in measures["2.0"].items() if k != "n"})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(required=True)
    train = sub.add_parser("fit")
    train.add_argument("--train", type=Path, nargs="+", required=True)
    train.add_argument("--val", type=Path, nargs="+", required=True)
    train.add_argument("--epochs", type=int, default=16)
    train.add_argument("--seed", type=int, default=0)
    train.add_argument("--independent", action="store_true")
    train.set_defaults(command=fit)
    test = sub.add_parser("eval")
    test.add_argument("recordings", type=Path, nargs="+")
    test.add_argument("--independent", type=Path)
    test.add_argument("--out", type=Path, required=True)
    test.set_defaults(command=evaluate)
    for p in (train, test):
        p.add_argument("--run", type=Path, required=True)
        p.add_argument("--batch", type=int, default=96)
        p.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()
    torch.set_num_threads(2)
    args.command(args)


if __name__ == "__main__":
    main()
