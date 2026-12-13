"""Train proposals, traffic and a plan ranker from scratch. Hold out complete episodes."""
import argparse
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

from .v2 import Policy
from .v2_data import GRID, INPUTS
from .train_integrated import targets


def load(paths, device):
    keys = (*INPUTS, "action", "paths", "outcome", "valid", "shift", "xy")
    rows = []
    for p in paths:
        with np.load(p) as raw:
            rows.append({k: raw[k] for k in keys})
    batch = {k: torch.as_tensor(np.concatenate([r[k] for r in rows]), device=device) for k in keys}
    batch["observed"] = batch.pop("valid")
    return batch


def objective(net, d):
    scene = net.encode(d)
    proposals = net.actions(scene)
    err = F.smooth_l1_loss(proposals/net.scale, d["target"]/net.scale, reduction="none")
    imitation = (err.mean((-1,-2))*d["valid"]).sum()/d["valid"].sum()
    base, terms, delay, traffic = net.assess(scene, d, d["action"], d["paths"])
    bi, oi, xy, offset = traffic
    observed = d["observed"][bi, oi]
    position = F.smooth_l1_loss(xy/net.time[:, None], d["xy"][bi, oi]/net.time[:, None], reduction="none")
    position = (position.mean(-1)*observed).sum()/observed.sum().clamp_min(1)
    true = d["shift"][bi, :, oi]
    active = (true.amax(1) != true.amin(1)) & observed.bool()
    error = offset - true
    paired = (error-error.mean(1, keepdim=True)).abs().mean(1)
    contrast = (paired*active).sum()/active.sum().clamp_min(1)
    absolute = (error.abs().mean(1)*observed).sum()/observed.sum().clamp_min(1)
    score = d["score"]
    rank = F.cross_entropy(base-delay.detach()/GRID.horizon, score.softmax(1))
    outcome = F.smooth_l1_loss(terms, d["outcome"][..., 1:-2].asinh())
    loss = imitation + rank + outcome + position + absolute + contrast
    return loss, torch.stack((imitation, rank, outcome, position, absolute, contrast))


def prepare(net, paths, device, initialize):
    d = load(paths, device)
    targets(net, d, initialize)
    return d


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--val", nargs="+", required=True)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--epochs", type=int, default=15)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    args.out.mkdir(parents=True)
    torch.manual_seed(args.seed)
    torch.set_num_threads(2)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    net = Policy().to(device)
    paths = sorted(p for p in args.data.glob("*.npz") if p.stem not in args.val)
    train = prepare(net, paths, device, True)
    val = prepare(net, [args.data/(n+".npz") for n in args.val], device, False)
    print(device, len(train["action"]), len(val["action"]), sum(p.numel() for p in net.parameters()))
    opt = torch.optim.AdamW(net.parameters(), lr=3e-4)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.epochs)
    best = float("inf")
    for epoch in range(1, args.epochs+1):
        net.train()
        for ix in torch.randperm(len(train["action"]), device=device).split(args.batch):
            loss, _ = objective(net, {k: x[ix] for k, x in train.items()})
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1., error_if_nonfinite=True)
            opt.step()
        schedule.step()
        net.eval()
        with torch.no_grad():
            metrics = []
            for ix in torch.arange(len(val["action"]), device=device).split(args.batch):
                _, terms = objective(net, {k: x[ix] for k, x in val.items()})
                metrics.append(terms * len(ix))
            avg = torch.stack(metrics).sum(0)/len(val["action"])
        print(epoch, "proposal rank outcomes forecast response paired", avg.cpu().numpy().round(4))
        if avg.sum().item() < best:
            best = avg.sum().item()
            torch.save(dict(model=net.state_dict(), train=[p.stem for p in paths], val=args.val,
                            seed=args.seed, epoch=epoch), args.out/"best.pt")
    if device == "cuda":
        print("peak allocated MiB", torch.cuda.max_memory_allocated()/2**20)


if __name__ == "__main__":
    main()
