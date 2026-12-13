"""Train proposals, traffic and a plan ranker from scratch. Hold out complete episodes."""
import argparse
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

from .v2 import Policy, transition_cost
from .v2_data import GRID, INPUTS, recorded_plans
from .train_integrated import targets


def load(paths, device, empty_road, plan_runs=None):
    keys = (*INPUTS, "action", "paths", "outcome", "valid", "shift", "xy")
    rows = []
    for p in paths:
        with np.load(p) as raw:
            if ("eligible" in raw) != empty_road:
                raise ValueError(f"{p}: use --empty-road only with constrained road targets")
            rows.append({k: raw[k] for k in keys})
            if empty_road:
                rows[-1]["eligible"] = raw["eligible"].astype(bool)
            if plan_runs:
                folder, = [root/p.stem for root in plan_runs if (root/p.stem).is_dir()]
                rows[-1]["previous_plan"] = recorded_plans(folder, raw["t"])
    batch = {k: torch.as_tensor(np.concatenate([r[k] for r in rows]), device=device) for k in rows[0]}
    batch["observed"] = batch.pop("valid")
    if empty_road:
        keep = batch["eligible"].any(1)
        print("search with usable targets", int(keep.sum()), "/", len(keep))
        if not keep.any():
            raise ValueError("search found no eligible demonstration")
        batch = {k: v[keep] for k, v in batch.items()}
    return batch


def objective(net, d, rank_feasible=False):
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
    logits = base-delay.detach()/GRID.horizon
    if rank_feasible:
        logits = logits.masked_fill(~d["eligible"], torch.finfo(logits.dtype).min)
    rank = F.cross_entropy(logits, score.softmax(1))
    outcome = F.smooth_l1_loss(terms, d["outcome"][..., 1:-2].asinh())
    loss = imitation + rank + outcome + position + absolute + contrast
    return loss, torch.stack((imitation, rank, outcome, position, absolute, contrast))


def prepare(net, paths, device, initialize, empty_road, plan_runs=None):
    d = load(paths, device, empty_road, plan_runs)
    targets(net, d, initialize)
    if plan_runs:
        d["score"] -= transition_cost(d, d["paths"])
    return d


def exposure_order(train, epochs, seed, order):
    """Shuffle the same multiset for both arms, optionally moving one pass of road scenes to the front."""
    n = len(train["action"])
    indices = torch.randperm(n * epochs, generator=torch.Generator().manual_seed(seed)) % n
    if order == "road-first":
        simple = ~torch.stack([train[k].bool().flatten(1).any(1)
                               for k in ("light_mask", "junction_mask", "conflict_mask")]).any(0).cpu()
        first = simple[indices]
        first &= first.cumsum(0) <= n
        print("road scenes / initial exposures", int(simple.sum()), int(first.sum()))
        indices = torch.cat((indices[first], indices[~first]))
    return indices.view(epochs, n).to(train["action"].device)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--val", nargs="+", required=True)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--epochs", type=int, default=15)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--order", choices=("mixed", "road-first"),
                    help="compare matched empty-road exposure schedules using last.pt")
    ap.add_argument("--empty-road", action="store_true")
    ap.add_argument("--rank-feasible", action="store_true",
                    help="learn preferences only among eligible motions and enable the empty-road filter at inference")
    ap.add_argument("--visits", type=Path, help="aggregate relabelled visits on the training drives")
    ap.add_argument("--temporal-from", type=Path, help="freeze a feasible ranker and train its temporal correction")
    ap.add_argument("--plan-runs", type=Path, nargs="+", help="original 10 Hz episode roots for the training and validation NPZs")
    args = ap.parse_args()
    if args.order and (not args.rank_feasible or args.temporal_from):
        ap.error("--order compares empty-road feasible rankers trained from scratch")
    if args.rank_feasible and not args.empty_road:
        ap.error("--rank-feasible requires --empty-road")
    if bool(args.temporal_from) != bool(args.plan_runs) or (args.temporal_from and not args.rank_feasible):
        ap.error("use --temporal-from with --plan-runs and --rank-feasible")
    paths = sorted(p for p in args.data.glob("*.npz") if p.stem not in args.val)
    if args.visits:
        originals = {p.stem.rsplit("__", 1)[0] for p in paths}
        held_out = {name.rsplit("__", 1)[0] for name in args.val}
        visits = sorted(args.visits.glob("*.npz"))
        if not args.empty_road or not visits or any(
                p.stem.rsplit("__", 1)[0] not in originals - held_out for p in visits):
            ap.error("aggregate only visits from the original training drives")
        paths.extend(visits)
    args.out.mkdir(parents=True)
    torch.manual_seed(args.seed)
    torch.set_num_threads(2)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    net = Policy(temporal_rank=bool(args.temporal_from)).to(device)
    if args.temporal_from:
        ck = torch.load(args.temporal_from, map_location=device, weights_only=True)
        if not ck.get("rank_feasible") or set(ck["train"]) != {p.stem for p in paths} or set(ck["val"]) != set(args.val):
            ap.error("the frozen ranker must use the same training and validation drives")
        init = {"replan."+k: v for k, v in net.replan.state_dict().items()}
        net.load_state_dict({**init, **ck["model"]})
        net.requires_grad_(False)
        net.replan.requires_grad_(True)
    train = prepare(net, paths, device, not args.temporal_from, args.empty_road, args.plan_runs)
    val = prepare(net, [args.data/(n+".npz") for n in args.val], device, False, args.empty_road, args.plan_runs)
    print(device, len(train["action"]), len(val["action"]), sum(p.numel() for p in net.parameters()))
    opt = torch.optim.AdamW(net.parameters(), lr=3e-4)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.epochs)
    best = float("inf")
    order = exposure_order(train, args.epochs, args.seed, args.order) if args.order else None
    for epoch in range(1, args.epochs+1):
        net.train()
        indices = order[epoch-1] if order is not None else torch.randperm(len(train["action"]), device=device)
        for ix in indices.split(args.batch):
            loss, _ = objective(net, {k: x[ix] for k, x in train.items()}, args.rank_feasible)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1., error_if_nonfinite=True)
            opt.step()
        schedule.step()
        net.eval()
        with torch.no_grad():
            metrics = []
            for ix in torch.arange(len(val["action"]), device=device).split(args.batch):
                _, terms = objective(net, {k: x[ix] for k, x in val.items()}, args.rank_feasible)
                metrics.append(terms * len(ix))
            avg = torch.stack(metrics).sum(0)/len(val["action"])
        print(epoch, "proposal rank outcomes forecast response paired", avg.cpu().numpy().round(4))
        checkpoint = dict(model=net.state_dict(), train=[p.stem for p in paths], val=args.val,
                          road_limits=args.empty_road, rank_feasible=args.rank_feasible,
                          temporal_rank=bool(args.temporal_from), seed=args.seed, epoch=epoch)
        if args.order:
            checkpoint["order"] = args.order
            if epoch == args.epochs:
                torch.save(checkpoint, args.out/"last.pt")
        if avg.sum().item() < best:
            best = avg.sum().item()
            torch.save(checkpoint, args.out/"best.pt")
    if device == "cuda":
        print("peak allocated MiB", torch.cuda.max_memory_allocated()/2**20)


if __name__ == "__main__":
    main()
