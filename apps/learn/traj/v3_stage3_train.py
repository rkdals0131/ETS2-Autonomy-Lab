"""Stage 3 traffic supervision."""
import json
from pathlib import Path
import time

import numpy as np
import torch
import torch.nn.functional as F

from .v3 import V3, footprints, interactions, load_stage12_r0, relevant
from .v3_obs import SHAPES
from .v3_road_data import FeatureCache, CACHE, safety_legal
from .v3_train import batch_loss, loss_terms, load_data
from .v3_recordings import OUT

from .v3_road_train import ranking_pairs, proposal_loss, load_batch, dataset

V2 = Path("runs/v3-stage3-v2")
CACHE_ROOT = V2/"cache"
RUN_ROOT = Path("runs/v3-stage3-v3")
V1 = Path("runs/v3-stage3")
R0 = Path("runs/v3-road-v3/r0/best.pt")


def sim_wm_loss(future, logits, target, valid):
    """Simulation only. Train trajectories and mode logits without distorting C7's log_std calibration."""
    xy = future[..., :2]
    truth = target[..., None, :, :2].expand_as(xy)
    delta = xy - truth
    dist = (delta.square().sum(-1) + 1e-6).sqrt()
    winner = (dist.detach() * valid[..., None, :]).sum(-1).argmin(-1)
    pos = F.smooth_l1_loss(xy, truth, beta=1., reduction="none").sum(-1)
    counts = valid.sum(-1)
    wta = (pos * valid[..., None, :]).sum(-1) / counts.clamp_min(1)[..., None]
    loss = (wta - logits.log_softmax(-1)).gather(-1, winner[..., None]).squeeze(-1)
    mask = valid[..., None, :]
    n = valid.sum().clamp_min(1)
    outlier = ((dist-8.).relu()*mask).sum() / (n*future.size(2))
    winner_loss = (loss * (counts > 0)).sum() / (counts > 0).sum().clamp_min(1)
    return winner_loss + .05*outlier


def rank_margin(scores, y, use):
    pairs = ranking_pairs(y, use)
    non_crash = use & (y[..., 0] >= .2) & (y[..., 8] > 0)
    crash = use & (y[..., 0] == 0)
    pairs |= non_crash[:, :, None] & crash[:, None, :] & (y[:, :, None, 8] > y[:, None, :, 8])
    margin = (.15+scores[:, None, :]-scores[:, :, None]).relu()
    return 2.*(pairs*margin).sum()/pairs.sum().clamp_min(1)


def hydra(heads, y, use, traffic):
    safety = F.binary_cross_entropy(heads[..., :4], y[..., :4], reduction="none")
    quality = F.smooth_l1_loss(heads[..., 4:8], y[..., 4:8], beta=.1, reduction="none")
    # Empty-road courtesy remains learned. Traffic courtesy is fixed by Scorer.
    quality[..., 2] = quality[..., 2].masked_fill(traffic.reshape(-1, 1), 0.)
    return ((safety.sum(-1)+2*quality.sum(-1))*use).sum()/use.sum().clamp_min(1)


def pack_traffic(src, cache):
    with np.load(src) as f:
        x = dict(f)
    controls = x.pop("controls")
    x["features"] = cache(x, x["paths"], controls)
    x["request"] = controls[..., 1]
    return x


@torch.no_grad()
def live_features(net, o, enc, short, static):
    ids = relevant(o, short)
    p = short[..., :4]
    queries = torch.cat((p, p[:, :1]), 1)
    mask = (torch.arange(queries.size(1), device=p.device) < p.size(1)).expand(len(p), -1)
    world = net.world(o, enc, ids, queries, mask)
    traffic = interactions(o, ids, *footprints(short, o["rig_bodies"]), world, short)
    return torch.cat((torch.stack(traffic[:5], -1), static[..., 5:16], torch.stack(traffic[5:], -1)), -1)


def objectives(net, traffic, empty):
    n = len(traffic["short"])
    fields = (*SHAPES, "paths", "request", "labels", "present", "target", "target_mask", "winner_mode")
    x = {k: torch.cat((traffic[k], empty[k])) for k in fields}
    o = {k: x[k] for k in SHAPES}
    sim = {k: v[:n] for k, v in o.items()}
    with torch.autocast("cuda", dtype=torch.bfloat16):
        enc = net.encoder(o)
        _, paths, controls, _ = net.proposal(o, enc, articulated=False)
        # Don't reuse detached autocast weights for the supervised World pass.
        with torch.autocast("cuda", dtype=torch.bfloat16, cache_enabled=False):
            f = live_features(net, sim, tuple(v[:n] for v in enc), traffic["short"], traffic["features"])
        features = torch.cat((f, F.pad(empty["features"], (0, 2), value=1.)))
        heads, scores = net.scorer(x["paths"], x["request"], enc, features)
        present = torch.rand(n, 1, device=paths.device) >= .30
        pred, logits = net.forecast(sim, traffic["wm_condition"][:, None], present)
    wm_sim = sim_wm_loss(pred[:, 0], logits[:, 0], traffic["wm_truth"], traffic["wm_valid"])
    prop = sum(proposal_loss(x, paths, controls))
    use, y = x["present"], x["labels"]
    aux = hydra(heads, y, use, enc[1][:, 5:37].any(-1))
    p = (y[..., 8]/.05).masked_fill(~use, -1e9).softmax(1)
    logp = (scores/.05).masked_fill(~use, -1e9).log_softmax(1)
    rank = F.kl_div(logp, p, reduction="batchmean") + rank_margin(scores, y, use)
    return torch.stack((prop, aux, rank, .5*wm_sim))


def initialize(checkpoint=R0, decay=1.):
    net = V3()
    load_stage12_r0(net, torch.load(checkpoint, map_location="cpu", weights_only=True))
    net.world.requires_grad_(True)
    net.cuda().train()
    groups = [dict(params=getattr(net, name).parameters(), lr=lr*decay)
              for name, lr in (("encoder", 5e-6), ("world", 5e-5), ("proposal", 1e-4), ("scorer", 1e-4))]
    return net, torch.optim.AdamW(groups, weight_decay=.01, fused=True)


def probe(grid):
    torch.manual_seed(0)
    with np.load(grid) as f:
        sim = dict(f) if "short" in f else pack_traffic(grid, FeatureCache(24, traffic=True))
    ids = np.flatnonzero(sim["agents"][:, :, -1, 6].any(1))[:42]
    traffic = {k: torch.from_numpy(v[ids]).cuda() for k, v in sim.items() if v.ndim}
    with np.load(next((CACHE/"train").glob("*.npz"))) as f:
        empty = {k: torch.from_numpy(f[k][:22]).cuda() for k in f.files}
    recordings = load_data(sorted((OUT/"train").glob("*.npz"))[:1], "train", "cuda")
    torch.cuda.empty_cache()
    net, opt = initialize()
    torch.cuda.synchronize()
    torch.cuda.reset_peak_memory_stats()
    start = time.perf_counter()
    losses = objectives(net, traffic, empty)
    losses.sum().backward()
    c7, count = batch_loss(net, recordings, torch.arange(32, device="cuda"))
    c7 = c7/count.clamp_min(1)
    (.5*c7).backward()
    torch.cuda.synchronize()
    ms = (time.perf_counter()-start)*1000
    grads = {name: torch.cat([p.grad.flatten() for p in mod.parameters() if p.grad is not None])
             for name, mod in net.named_children()}
    report = dict(traffic=len(ids), empty=len(empty["labels"]), losses=losses.tolist(), c7=c7.item(),
                  valid_8s=int(traffic["wm_valid"][:, :, -1].sum()), ms=ms,
                  grad_norm={k: v.norm().item() for k, v in grads.items()},
                  nonfinite=sum(int((~v.isfinite()).sum()) for v in grads.values()),
                  allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                  reserved_mib=torch.cuda.max_memory_reserved()/2**20)
    print(report)
    (RUN_ROOT/"gate-d2.json").write_text(json.dumps(report, indent=2))
    opt.zero_grad(set_to_none=True)



def validation_batches(data):
    if isinstance(data, Path):
        # Stream held-out shards so both train pools fit in host memory.
        for path in sorted(data.glob("*.npz")):
            with np.load(path) as f:
                yield from validation_batches({k: torch.from_numpy(f[k]) for k in f.files})
    else:
        device = data["agents"].device
        for ids in torch.arange(len(data["agents"]), device=device).split(32):
            yield load_batch(data, ids)


@torch.inference_mode()
def evaluate(net, data, c7=False):
    """RAW ranking on the held-out candidate pool. Future labels enter only the forecast loss."""
    net.eval()
    totals = torch.zeros(9, device="cuda", dtype=torch.float64)
    scenes = 0
    for x in validation_batches(data):
        scenes += len(x["agents"])
        o = {k: x[k] for k in SHAPES if k in x}
        with torch.autocast("cuda", dtype=torch.bfloat16):
            enc = net.encoder(o)
            if not c7:
                f = x["features"]
                if "short" in x:
                    f = live_features(net, o, enc, x["short"], f)
                _, scores = net.scorer(x["paths"], x["request"], enc, f)
                y, use = x["labels"], x["present"]
                choice = scores.masked_fill(~use, -torch.inf).argmax(1)
                picked = y[torch.arange(len(y), device="cuda"), choice]
                best = y[..., 8].masked_fill(~use, -torch.inf).amax(1)
                totals[0] += safety_legal(picked).sum()
                totals[1] += (picked[:, 0] == 0).sum()
                totals[2] += (best-picked[:, 8]).sum()
                if "short" not in x:
                    continue
            prefix = "" if c7 else "wm_"
            target, valid = x[prefix+"truth"], x[prefix+"valid"]
            present = torch.ones(len(target), 1, dtype=torch.bool, device="cuda")
            actor_ids = torch.arange(31, device="cuda").expand(len(target), -1)
            future, logits, _ = net.world(o, enc, actor_ids, x[prefix+"condition"][:, None], present)
        pred = future[:, 0]
        if c7:
            loss, count = loss_terms(pred, logits[:, 0], target, valid)
        else:
            count = valid.bool().any(-1).sum()
            loss = sim_wm_loss(pred, logits[:, 0], target, valid)*count
        totals[3] += loss
        totals[4] += count
        dist = (pred[..., :2]-target[:, :, None, :, :2]).norm(dim=-1)
        for k, steps in enumerate((8, 16)):
            mask = valid[..., :steps]
            err = (dist[..., :steps]*mask[:, :, None]).sum(-1)/mask.sum(-1, keepdim=True).clamp_min(1)
            totals[5+2*k] += (err.amin(-1)*mask[..., -1]).sum()
            totals[6+2*k] += mask[..., -1].sum()
    legal, crashes, regret, loss, n, ade4, n4, ade8, n8 = totals.tolist()
    result = dict(scenes=scenes)
    if not c7:
        result.update(safety_legal=legal/result["scenes"], collisions=int(crashes),
                      mean_regret=regret/result["scenes"])
    if n:
        result.update(wm_loss=loss/n, minADE4=ade4/n4)
        if n8:
            result["minADE8"] = ade8/n8
    return result


def train(run, epochs, parent, traffic_dirs, pilot=False):
    torch.manual_seed(0)
    net, opt = initialize(parent, .5 if parent != R0 else 1.)
    c7 = {s: load_data(sorted((OUT/s).glob("*.npz")), s, "cuda") for s in ("train", "val")}
    reference = net if parent == R0 else initialize()[0]
    baseline = evaluate(reference, c7["val"], True)
    road = CACHE/"dev"
    empty_baseline = evaluate(reference, road)
    del reference
    run.mkdir(parents=True, exist_ok=False)
    print("reference C7", baseline, flush=True)
    (run/"baseline.json").write_text(json.dumps(dict(c7=baseline, empty=empty_baseline), indent=2))
    dev = CACHE_ROOT/"dev"
    sim = dataset(traffic_dirs)
    empty = dataset([CACHE/"train"])
    # Keep the extra DAgger candidates out of the empty-road softmax.
    extra = sim["paths"].size(1)-empty["paths"].size(1)
    pool = torch.where(sim["agents"][:, :, -1, 6].bool().any(1))[0]
    steps = len(pool)//42
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs*steps)
    print("traffic", len(pool), "steps", steps, "epochs", epochs, flush=True)
    a = load_batch(sim, pool[:42])
    b = load_batch(empty, torch.arange(22))

    def backward():
        net.zero_grad(set_to_none=True)
        x = b
        if extra:
            x = dict(b)
            for key in ("paths", "labels", "request", "features", "present"):
                v = b[key]
                x[key] = torch.cat((v, v.new_zeros(len(v), extra, *v.shape[2:])), 1)
        losses = objectives(net, a, x)
        losses.sum().backward()
        return losses.detach()

    net.train()
    stream = torch.cuda.Stream()
    stream.wait_stream(torch.cuda.current_stream())
    with torch.cuda.stream(stream):
        for _ in range(3):
            backward()
    stream.synchronize()
    graph = torch.cuda.CUDAGraph()
    with torch.cuda.graph(graph, stream=stream):
        losses = backward()
    best, history = None, []
    for epoch in range(1, epochs+1):
        net.train()
        start = time.perf_counter()
        running = torch.zeros_like(losses)
        replay = torch.zeros((), device="cuda")
        count = 0
        order = pool[torch.randperm(len(pool))[:steps*42]]
        roads = torch.randint(len(empty["labels"]), (steps, 22))
        for step, (i, j) in enumerate(zip(order.split(42), roads), 1):
            load_batch(sim, i, a)
            load_batch(empty, j, b)
            graph.replay()
            if (schedule.last_epoch+1) % 2 == 0:
                ids = torch.randint(len(c7["train"]["truth"]), (32,), device="cuda")
                value, weight = batch_loss(net, c7["train"], ids)
                value = value/weight.clamp_min(1)
                (.5*value).backward()
                replay += value.detach()
                count += 1
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1., error_if_nonfinite=True)
            if not losses.isfinite().all():
                raise ArithmeticError("Nonfinite Stage 3 objective")
            opt.step()
            schedule.step()
            running += losses
            if step % 250 == 0:
                print(epoch, step, (running/step).tolist(), flush=True)
        c7_val = evaluate(net, c7["val"], True)
        stats = dict(epoch=epoch, train=(running/steps).tolist(), replay=replay.item()/count,
                     c7=c7_val, train_s=time.perf_counter()-start,
                     reserved_mib=torch.cuda.max_memory_reserved()/2**20)
        if c7_val["minADE4"] >= baseline["minADE4"]*1.1:
            (run/"stop.json").write_text(json.dumps(stats, indent=2))
            raise ArithmeticError("C7 minADE4 regressed by at least ten percent")
        traffic, clear = evaluate(net, dev), evaluate(net, road)
        comp = (-5*traffic["collisions"]/traffic["scenes"] + traffic["safety_legal"]
                - 2*traffic["mean_regret"] - .05*traffic["minADE8"] + .5*clear["safety_legal"])
        stats.update(traffic=traffic, empty=clear, comp=comp)
        print(stats, flush=True)
        history.append(stats)
        (run/"history.json").write_text(json.dumps(history, indent=2, allow_nan=False))
        preserves_empty = (clear["safety_legal"] >= empty_baseline["safety_legal"] - .003
                           and clear["mean_regret"] <= max(empty_baseline["mean_regret"] * 1.5, .0015))
        preserves_c7 = c7_val["minADE4"] < baseline["minADE4"] * 1.05
        if pilot or (preserves_empty and preserves_c7):
            torch.save(dict(model=net.state_dict(), stats=stats), run/f"epoch-{epoch}.pt")
        if preserves_empty and preserves_c7 and (best is None or comp > best):
            best = comp
            torch.save(dict(model=net.state_dict(), stats=stats), run/"best.pt")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--epochs", type=int)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--round", type=int, choices=(0, 1, 2), default=0)
    parser.add_argument("--probe", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(1)
    RUN_ROOT.mkdir(parents=True, exist_ok=True)
    if args.probe:
        probe(args.probe)
    elif args.pilot:
        train(RUN_ROOT/"pilot", 2, R0, [CACHE_ROOT/"train"], pilot=True)
    else:
        r = args.round
        folders = [CACHE_ROOT/"train", *(CACHE_ROOT/f"dagger{i}" for i in range(1, r+1))]
        train(RUN_ROOT/f"r{r}_s3", args.epochs or (4 if r else 8),
              RUN_ROOT/f"r{r-1}_s3/best.pt" if r else R0, folders)
        from .v3_stage3_eval import select_epoch
        select_epoch(RUN_ROOT/f"r{r}_s3")
        if r == 1:
            from .v3_stage3_eval import select_round
            select_round()

