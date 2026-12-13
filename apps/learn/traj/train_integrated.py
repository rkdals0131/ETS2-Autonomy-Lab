"""Distill offline continuous search and predict the value of each realized motion."""
import argparse
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from . import nets, scene as S
from .integrated import KNOTS, Policy, value


def data(paths, device):
    items = []
    for p in paths:
        with np.load(p) as f:
            items.append({k: f[k] for k in (*S.INPUT_NAMES, "action", "paths", "outcome")})
    return {k: torch.from_numpy(np.concatenate([item[k] for item in items])).to(device) for k in items[0]}


def targets(net, d, initialize=False):
    action = d["action"]
    scores = value(d["outcome"])
    if "eligible" in d:
        scores = scores.masked_fill(~d["eligible"], -torch.inf)
    if initialize:
        best = action[torch.arange(len(scores)), scores.argmax(1)]
        net.scale.copy_(action.std((0, 1, 2)))
        x = (best/net.scale).flatten(1).cpu().numpy().astype(float)
        centers = nets.centers(x, len(net.anchors))
        net.anchors.copy_(action.new_tensor(centers).view(-1, KNOTS, 2)*net.scale)
    distance = ((action[:, :, None]-net.anchors)/net.scale).square().mean((-1, -2))
    member = F.one_hot(distance.argmin(2), len(net.anchors)).bool()
    if "eligible" in d:
        member &= d["eligible"][..., None]
    winner = scores[:, :, None].masked_fill(~member, -torch.inf).argmax(1)
    d["target"] = action[torch.arange(len(action))[:, None], winner]
    d["valid"] = member.any(1)
    d["score"] = scores


def loss(net, d):
    h = net.encode(*(d[k] for k in S.INPUT_NAMES))
    pred = net.actions(h)
    q, terms = net.critic(h, d["action"], d["paths"])
    proposal = F.smooth_l1_loss(pred/net.scale, d["target"]/net.scale, reduction="none").mean((-1,-2))
    imitate = (proposal*d["valid"]).sum() / d["valid"].sum()
    score = d["score"]
    regression = F.smooth_l1_loss(q, score.asinh())
    ranking = F.cross_entropy(q, score.softmax(1))
    outcome = F.smooth_l1_loss(terms, d["outcome"].asinh())
    picked = score.gather(1, q.argmax(1, keepdim=True)).mean()
    return imitate + regression + outcome + ranking, torch.stack((
        imitate, regression, outcome, ranking, score[:, 0].mean(), picked, score.max(1).values.mean()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--val", nargs="+", required=True, help="held out run names")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--batch", type=int, default=64)
    args = ap.parse_args()
    torch.manual_seed(args.seed)
    torch.set_num_threads(2)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    runs = sorted(args.data.glob("*.npz"))
    train_paths = [p for p in runs if p.stem not in args.val]
    train = data(train_paths, device)
    val = data([args.data/(name+".npz") for name in args.val], device)
    net = Policy().to(device)
    targets(net, train, True)
    targets(net, val)
    print("train, val, parameters",len(train["action"]),len(val["action"]),sum(p.numel() for p in net.parameters()))
    opt = torch.optim.AdamW(net.parameters(), lr=3e-4)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.epochs)
    best = float("inf")
    args.out.mkdir(parents=True)
    for epoch in range(args.epochs):
        net.train()
        for ix in torch.randperm(len(train["action"]), device=device).split(args.batch):
            objective, _ = loss(net, {k: x[ix] for k,x in train.items()})
            opt.zero_grad(set_to_none=True)
            objective.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.)
            opt.step()
        schedule.step()
        net.eval()
        with torch.no_grad():
            chunks = [loss(net, {k: x[ix] for k,x in val.items()}) for ix in
                      torch.arange(len(val["action"]), device=device).split(args.batch)]
            score, stats = (torch.stack(xs).mean(0).cpu().numpy() for xs in zip(*chunks))
        print(epoch+1, "validation", round(float(score),4), np.round(stats,4), flush=True)
        if score < best:
            best = float(score)
            torch.save(dict(model=net.state_dict(), modes=len(net.anchors), seed=args.seed, epoch=epoch+1,
                            train=[p.stem for p in train_paths], val=args.val), args.out/"best.pt")
    if device == "cuda":
        print("peak MiB", torch.cuda.max_memory_allocated()/2**20)


if __name__ == "__main__":
    main()
