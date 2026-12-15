"""Train the empty-road proposal and scorer, retaining the P0 world decoder."""
import argparse
import gzip
import json
from collections import deque
from pathlib import Path
import time

import numpy as np
import torch
import torch.nn.functional as F

from .v3 import V3, take, load_stage12_r0
from .v3_obs import SHAPES, observe
from .v3_teacher import CoupledDecoder, evaluate, observe as teacher_observe
from .v3_road_data import CACHE, ROOT, decision_metrics, safety_legal, summarize_decisions
from mppi import road
from .v3_recordings import OUT
from .v3_train import batch_loss, load_data


def dataset(folders):
    paths = [p for folder in folders for p in sorted(folder.glob("*.npz"))]
    # Preallocate contiguous host arrays, keeping the full dataset out of VRAM.
    n = 0
    for p in paths:
        with np.load(p) as f:
            n += len(f["winner_mode"])
    extra = len(folders) > 1
    tensors = {}
    start = 0
    for p in paths:
        with np.load(p) as f:
            size = len(f["winner_mode"])
            for key in f.files:
                a = torch.from_numpy(f[key])
                if key not in tensors:
                    shape = list(a.shape[1:])
                    if extra and key in ("labels", "paths", "request", "present", "features", "short"):
                        shape[0] = 40
                    tensors[key] = torch.zeros(n, *shape, dtype=a.dtype)
                dest = tensors[key][start:start+size]
                if dest.shape != a.shape:
                    dest = dest[:, :a.shape[1]]
                dest.copy_(a)
            start += size
    return tensors


def encode_target(path, request):
    return torch.cat((path[..., :2], path[..., 2:3].cos(), path[..., 2:3].sin(),
                      path[..., 3:4], request[..., None]), -1)


def ranking_pairs(y, use):
    safe = safety_legal(y)
    pairs = (use & safe)[:, :, None] & (use & ~safe)[:, None, :]
    preferred = y[:, :, None, 8] > y[:, None, :, 8]
    critical = y[..., :4].amin(-1) < .5
    pairs = pairs & (preferred | critical[:, None, :])
    return pairs


def rank_margin(scores, y, use):
    pairs = ranking_pairs(y, use)
    margin = (.15+scores[:, None, :]-scores[:, :, None]).relu()
    return 2.*(pairs*margin).sum()/pairs.sum().clamp_min(1)


def objectives(model, x):
    o = {k: x[k] for k in SHAPES}
    with torch.autocast("cuda", dtype=torch.bfloat16):
        enc = model.encoder(o)
        # Articulation does not influence the drive axle. L_prop only supervises the latter.
        _, paths, controls, _ = model.proposal(o, enc, articulated=False)
        heads, scores = model.scorer(x["paths"], x["request"], enc, x["features"])
    anchor, winner = proposal_loss(x, paths, controls)
    return road_losses(x, heads, scores, anchor, winner)


def proposal_loss(x, paths, controls):
    pred = encode_target(paths[..., 4::5, :], controls[..., 4::5, 1])
    pred = torch.cat((pred, take(pred, x["winner_mode"])[:, None]), 1)
    target = encode_target(x["target"], x["target"][..., 4])
    err = F.smooth_l1_loss(pred, target, reduction="none").mean((-1, -2))
    valid = x["target_mask"]
    anchor = (err[:, :-1]*valid[:, :-1]).sum()/valid[:, :-1].sum().clamp_min(1)
    winner = (err[:, -1]*valid[:, -1]).sum()/valid[:, -1].sum().clamp_min(1)
    return anchor, winner


def road_losses(x, heads, scores, anchor, winner):
    # Every recorded candidate participates, including zero-score paths. Only -1 slots are missing.
    use, y = x["present"], x["labels"]
    safety = F.binary_cross_entropy(heads[..., :4], y[..., :4], reduction="none")
    quality = F.smooth_l1_loss(heads[..., 4:8], y[..., 4:8], beta=.1, reduction="none").sum(-1)
    bce = (safety*use[..., None]).sum((0, 1))/use.sum().clamp_min(1)
    hydra = bce.sum()+2.*(quality*use).sum()/use.sum().clamp_min(1)
    p = (y[..., 8]/.05).masked_fill(~use, -1e9).softmax(1)
    logp = (scores/.05).masked_fill(~use, -1e9).log_softmax(1)
    rank = -(p*logp).sum(1).mean()
    penalty = rank_margin(scores, y, use)
    return torch.cat((torch.stack((anchor+winner, hydra, rank+penalty)), bce, penalty[None]))


def load_batch(source, ids, dest=None):
    if dest is None:
        dest = {k: torch.empty((len(ids), *v.shape[1:]), dtype=v.dtype, device="cuda") for k, v in source.items()}
    for k, dst in dest.items():
        dst.copy_(source[k].index_select(0, ids), non_blocking=True)
    return dest


def optimizer(net, epochs, steps, round_id):
    net.world.requires_grad_(False)
    groups = [dict(params=net.encoder.parameters(), lr=1e-5 if round_id else 3e-5),
              dict(params=[*net.proposal.parameters(), *net.scorer.parameters()], lr=(3e-4, 1e-4, 5e-5)[round_id])]
    opt = torch.optim.AdamW(groups, weight_decay=.01, fused=True)
    return opt, torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs*steps)


def backward(net, x):
    net.zero_grad(set_to_none=True)
    losses = objectives(net, x)
    losses[:3].sum().backward()
    return losses.detach()


def clip(net):
    return torch.nn.utils.clip_grad_norm_([p for p in net.parameters() if p.requires_grad], 1.)


def probe(net, opt, x):
    # Measure one actual minibatch before the first update, with no optimizer side effects.
    torch.cuda.synchronize()
    start = time.perf_counter()
    losses = backward(net, x)
    norm = clip(net)
    torch.cuda.synchronize()
    ms = (time.perf_counter()-start)*1000
    g = torch.cat([p.grad.flatten() for p in net.proposal.parameters()])
    result = dict(losses=losses.tolist(), norm=norm.item(), proposal_norm=g.norm().item(),
                  nonfinite=int((~g.isfinite()).sum()), forward_backward_ms=ms,
                  reserved_mib=torch.cuda.max_memory_reserved()/2**20)
    print("first batch", result)
    if result["nonfinite"] or not result["proposal_norm"] or not norm.isfinite():
        raise ArithmeticError("invalid proposal gradient")
    opt.zero_grad(set_to_none=True)
    return result


def init(round_id, parent=None):
    net = V3()
    if round_id:
        state = torch.load(ROOT/f"r{round_id-1 if parent is None else parent}"/"best.pt", map_location="cpu", weights_only=True)
        load_stage12_r0(net, state)
    else:
        net.load_p0(torch.load(OUT/"fit/best.pt", map_location="cpu", weights_only=True))
    return net.cuda()


def train(args):
    torch.manual_seed(0)
    net = init(args.round, args.parent)
    if args.probe:
        with np.load(sorted((CACHE/"train").glob("*.npz"))[0]) as src:
            sample = {k: torch.from_numpy(src[k]) for k in src.files}
        opt, _ = optimizer(net, 1, 1, args.round)
        probe(net, opt, load_batch(sample, torch.arange(64)%len(sample["labels"])))
        return
    run = ROOT/f"r{args.round}"
    train = dataset([CACHE/"train"]+[ROOT/f"dagger{i+1}" for i in range(args.round)])
    dev = dataset([CACHE/"dev"])
    recordings = load_data(sorted((OUT/"train").glob("*.npz")), "train", "cuda")
    count = len(train["labels"])
    steps = count//64
    opt, schedule = optimizer(net, args.epochs, steps, args.round)
    print("train", count, "dev", len(dev["labels"]), "steps/epoch", steps)
    run.mkdir(parents=True, exist_ok=False)
    x = load_batch(train, torch.randperm(count)[:64])
    info = probe(net, opt, x)
    (run/"probe.json").write_text(json.dumps(info, indent=2))
    stream = torch.cuda.Stream()
    stream.wait_stream(torch.cuda.current_stream())
    with torch.cuda.stream(stream):
        for _ in range(3):
            backward(net, x)
    stream.synchronize()
    graph = torch.cuda.CUDAGraph()
    with torch.cuda.graph(graph, stream=stream):
        losses = backward(net, x)
    # Graph owns the fixed .grad storage. Every replay overwrites it.
    replay = list(replay_frames(20))
    best, history = None, []
    for epoch in range(1, args.epochs+1):
        net.train()
        start = time.perf_counter()
        running = torch.zeros_like(losses)
        wm = torch.zeros((), device="cuda")
        replays = 0
        for ids in torch.randperm(count)[:steps*64].split(64):
            load_batch(train, ids, x)
            graph.replay()
            # The graph overwrites .grad. Accumulate the shared encoder replay before clipping.
            if (schedule.last_epoch+1) % 4 == 0:
                slots = torch.randint(len(recordings["truth"]), (32,), device="cuda")
                loss, weight = batch_loss(net, recordings, slots)
                replay_loss = loss/weight.clamp_min(1)
                (.5*replay_loss).backward()
                wm += replay_loss.detach()
                replays += 1
            clip(net)
            opt.step()
            schedule.step()
            running += losses
        train_loss = (running/steps).tolist()
        seconds = time.perf_counter()-start
        if not np.isfinite(train_loss+[wm.item()]).all():
            raise ArithmeticError("nonfinite training objective")
        val = validation(net, dev)
        result = selection(net, replay)
        stats = dict(epoch=epoch, step=epoch*steps, train=train_loss[:3], dev=val[:3], **result,
                     train_bce=train_loss[3:7], dev_bce=val[3:7], train_margin=train_loss[7], dev_margin=val[7],
                     replay_count=replays, wm=wm.item()/replays,
                     train_s=round(seconds, 2), step_ms=round(1000*seconds/steps, 2),
                     allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                     reserved_mib=torch.cuda.max_memory_reserved()/2**20)
        print(stats, flush=True)
        history.append(stats)
        key = (result["safety_legal"], -result["mean_regret"], -sum(val[:3]))
        if best is None or key > best:
            best = key
            torch.save(dict(model=net.state_dict(), stats=stats), run/"best.pt")
        (run/"history.json").write_text(json.dumps(history, indent=2))


@torch.inference_mode()
def validation(net, dev):
    net.eval()
    n = len(dev["labels"])
    losses = []
    for ids in torch.arange(n).split(64):
        losses.append(objectives(net, load_batch(dev, ids))*len(ids))
    return (torch.stack(losses).sum(0)/n).tolist()


def replay_frames(stride):
    """Independent Dev-Val teacher drives with original scene geometry, seed 451000."""
    for file in sorted(Path("runs/v3-step0/teacher-r3").glob("*/policy_scenes.jsonl.gz")):
        history = deque(maxlen=21)
        previous = None
        with gzip.open(file) as stream:
            for j, line in enumerate(stream):
                row = json.loads(line)
                scene = row["scene"]
                if j % stride == 0:
                    o, _ = observe(scene, history, previous)
                    # Match the 10 Hz teacher continuity term using only the preceding logged plan.
                    prior = None
                    if previous:
                        old, traj = previous
                        path = np.asarray(traj)
                        xy = np.column_stack([np.interp(np.arange(1, 81)*.1, path[:, 0], col)
                                              for col in path[:, 1:3].T])
                        prior = old["t"], road.to_world(old["pose"], xy)
                    yield scene, o, prior
                previous = (scene, row["answer"]["traj"])
                history.append(scene)


@torch.inference_mode()
def selection(net, frames):
    net.eval()
    decoder = CoupledDecoder()
    decisions = []
    for i in range(0, len(frames), 32):
        batch = frames[i:i+32]
        x = {k: torch.from_numpy(np.stack([o[k] for _, o, _ in batch])).cuda() for k in SHAPES}
        out = net(x, empty=True)
        for (scene, _, prior), commands, choice in zip(batch, out["controls"].cpu().numpy(), out["choice"].tolist()):
            w = teacher_observe(decoder, scene)
            score = evaluate(decoder, scene, w, commands, prior)
            decisions.append(decision_metrics(score.safety, score.score, choice))
    return summarize_decisions(decisions)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--round", type=int, choices=(0, 1, 2), default=0)
    parser.add_argument("--epochs", type=int, default=12)
    parser.add_argument("--parent", type=int, choices=(0, 1), help="last promoted round before fine-tuning")
    parser.add_argument("--probe", action="store_true")
    train(parser.parse_args())
