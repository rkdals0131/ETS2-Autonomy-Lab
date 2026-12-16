"""Stage 4B joint optimisation. One epoch covers the counterfactual snapshots once."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import torch
import torch.nn.functional as F

from . import v3_stage3_train as s3
from .v3 import terminal_features
from .v3_obs import SHAPES
from .v3_road_data import FeatureCache, safety_legal
from .v3_stage4_collect import check_split
from .v3_teacher import total_score

ROOT = Path("runs/v3-stage4-b/v3")
CF = Path("runs/v3-stage4/r1")
PARENT = s3.RUN_ROOT/"r1_s3/best.pt"
REPLAY = [s3.CACHE_ROOT/name for name in ("train", "dagger1", "dagger2") if (s3.CACHE_ROOT/name).is_dir()]


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False), encoding="utf8")


def clean_response(x, first_col_s):
    """Use the last completed half-second interval at or before contact."""
    t_grid = np.arange(1, 17, dtype=np.float32)*.5
    pre_col = ~x["collision"][..., None] | (t_grid <= first_col_s[..., None]+1e-6)
    near = np.linalg.norm(x["agents"][:, :31, -1, :2], axis=-1) <= 120.
    both = x["wm_valid"] & x["null_valid"][:, None] & near[:, None, :, None] & pre_col[:, :, None, :]
    delta = np.maximum(x["null_a"][:, None]-x["wm_a"], 0.)
    induced = np.where(both, delta, 0.).max(axis=(-1, -2))
    return pre_col, induced, np.clip((3.-induced)/2., 0., 1.)


def cf_labels(x, courtesy):
    sep = x["min_sep"]
    safety = x["teacher_safety"].copy()
    cpp_no_col = np.where(x["collision"], 0., np.where(sep < 0, 1., .2+.8*np.clip(sep/2, 0, 1)))
    reckless = ~x["collision"] & (safety[..., 0] < .5) & (courtesy < .8)
    safety[..., 0] = np.where(reckless, np.minimum(cpp_no_col, .2+.6*courtesy), cpp_no_col)
    quality = x["teacher_quality"].copy()
    quality[..., 2] = courtesy
    return np.concatenate((safety, quality, total_score(safety, quality)[..., None]), -1)


@torch.inference_mode()
def prepare_cf_cache():
    cache = None
    for role in ("train", "dev"):
        dest = ROOT/"cache"/f"{role}_cf_feat"
        dest.mkdir(parents=True, exist_ok=True)
        for src in sorted((CF/"cache"/f"{role}_cf").glob("*.npz")):
            path = dest/src.name
            if path.exists():
                continue
            with np.load(src) as f:
                check_split(role, str(f["strip"]))
                x = {k: f[k] for k in (*SHAPES, "paths", "controls", "present", "wm_condition", "wm_truth",
                                        "wm_valid", "null_truth", "null_valid", "collision")}
                for prefix in ("wm", "null"):
                    state = f[prefix+"_state"]
                    x[prefix+"_v"], x[prefix+"_a"] = state[..., 1], state[..., 2]
                x["pre_col"], x["induced_decel"], courtesy = clean_response(x, f["first_col_s"])
                x["labels"] = cf_labels(f, courtesy)
            if cache is None:
                cache = FeatureCache(6, traffic=True)
            u = x.pop("controls")
            x["request"] = u[..., 1]
            x["static"] = cache(x, x["paths"], u)[..., 5:16]
            if not all(np.isfinite(v).all() for v in x.values()):
                raise ArithmeticError(src)
            tmp = path.with_suffix(".part.npz")
            np.savez(tmp, **x)
            tmp.replace(path)


def cf_data(role):
    arrays = {}
    for p in sorted((ROOT/"cache"/f"{role}_cf_feat").glob("*.npz")):
        with np.load(p) as f:
            for k in f.files:
                arrays.setdefault(k, []).append(torch.from_numpy(f[k]))
    return {k: torch.cat(v) for k, v in arrays.items()}


def cf_forward(net, x):
    o = {k: x[k] for k in SHAPES}
    enc = net.encoder(o)
    condition = x["wm_condition"]
    query = torch.cat((condition, condition[:, :1]), 1)
    present = F.pad(x["present"], (0, 1), value=False)
    ids = torch.arange(31, device=query.device).expand(len(query), -1)
    pred, logits, active = net.world(o, enc, ids, query, present)
    prob = logits.softmax(-1)[..., None]
    mean = (prob[..., None]*pred[..., :2]).sum(-3)
    speed = (prob*torch.linalg.vector_norm(pred[..., 2:4], dim=-1)).sum(-2)
    v0 = o["agents"][:, None, :31, -1, 4:5].float()
    acc = torch.diff(speed, dim=-1, prepend=v0.expand_as(speed[..., :1]))/.5
    induced = (acc[:, -1:]-acc[:, :-1]).relu().masked_fill(~active[:, None, :, None], 0.).amax((-1, -2))
    # Scorer gets the same 12 actors as inference. Its gradients cannot change the forecasts.
    static = F.pad(x["static"], (5, 0))
    features = s3.live_features(net, o, enc, x["short"], static)
    if net.training:
        force = torch.rand_like(induced) < .5
        measured = x["induced_decel"]+.05*torch.rand_like(induced)
        features[..., 4] = torch.where(force, measured, features[..., 4])
    heads, scores = net.scorer(x["paths"], x["request"], tuple(t.detach() for t in enc), features,
                               terminal=terminal_features(o, x["paths"]))
    return pred, logits, mean, induced, speed, acc, heads, scores


def targets(x):
    truth = torch.cat((x["wm_truth"], x["null_truth"][:, None]), 1)
    observed = x["wm_valid"] & x["present"][..., None, None] & x["pre_col"][:, :, None, :]
    valid = torch.cat((observed, x["null_valid"][:, None]), 1)
    return truth, valid


def pair_errors(mean, truth, valid, induced):
    i, j = torch.triu_indices(mean.size(1), mean.size(1), 1, device=mean.device)
    use = valid[:, i] & valid[:, j]
    delta = truth[:, i]-truth[:, j]
    moved = (delta.square().sum(-1).masked_fill(~use, 0.).amax((-1, -2)) >= 4.)
    responsive = moved | ((induced[:, i]-induced[:, j]).abs() >= .8)
    return mean[:, i]-mean[:, j]-delta, use, responsive


def cf_world_loss(x, pred, logits, mean, induced, speed, acc):
    truth, valid = targets(x)
    # Flatten queries into the batch so the outlier penalty divides by the mode count.
    wta = s3.sim_wm_loss(pred.flatten(0, 1), logits.flatten(0, 1), truth.flatten(0, 1), valid.flatten(0, 1))
    diff, use, reactive = pair_errors(mean, truth, valid, F.pad(x["induced_decel"], (0, 1)))
    weight = use.float()*(1.+reactive[..., None, None])
    pos = F.smooth_l1_loss(diff, torch.zeros_like(diff), reduction="none").sum(-1)
    pos = (pos*weight).sum()/weight.sum().clamp_min(1)
    decel = F.smooth_l1_loss(induced, x["induced_decel"], beta=.5, reduction="none")
    noncol = x["present"] & ~x["collision"]
    decel = (decel*noncol).sum()/noncol.sum().clamp_min(1)
    v_true = torch.cat((x["wm_v"], x["null_v"][:, None]), 1)
    velocity = F.smooth_l1_loss(speed, v_true, beta=1., reduction="none")
    velocity = (velocity*valid).sum()/valid.sum().clamp_min(1)
    da_pred = (acc[:, -1:]-acc[:, :-1]).relu()
    da_true = (x["null_a"][:, None]-x["wm_a"]).clamp_min(0.)
    near = x["agents"][:, :31, -1, :2].norm(dim=-1) <= 120.
    # Conditional validity already excludes intervals after first contact.
    both = valid[:, :-1] & valid[:, -1:] & near[:, None, :, None]
    da_weight = both.float()*(1.+3.*(da_true >= .8))
    dense = F.smooth_l1_loss(da_pred, da_true, beta=.5, reduction="none")
    dense = (dense*da_weight).sum()/da_weight.sum().clamp_min(1)
    return torch.stack((wta, pos, decel, .5*velocity, 1.5*dense))


def rank(scores, y, use):
    p = (y[..., 8]/.05).masked_fill(~use, -1e9).softmax(1)
    logp = (scores/.05).masked_fill(~use, -1e9).log_softmax(1)
    return F.kl_div(logp, p, reduction="batchmean")+s3.rank_margin(scores, y, use)


def cf_scorer_loss(x, heads, scores):
    y, use = x["labels"], x["present"]
    aux = s3.hydra(heads, y, use, torch.ones_like(use[:, 0]))
    use_court = use & ~x["collision"]
    court = F.binary_cross_entropy(heads[..., 6].clamp(1e-5, 1-1e-5), y[..., 6], reduction="none")
    aux = aux+2*(court*use_court).sum()/use_court.sum().clamp_min(1)
    # Keep collision ranking gradients on safety, without teaching the courtesy head to predict a crash.
    frozen = torch.cat((heads[..., 4:6], heads[..., 6:7].detach(), heads[..., 7:8]), -1)
    scores = torch.where(x["collision"], total_score(heads[..., :4], frozen), scores)
    safe = use & safety_legal(y)
    good = safe & (y[..., 6] >= .8)
    pairs = good[:, :, None] & (safe & ~good)[:, None, :] & (y[:, :, None, 8] > y[:, None, :, 8])
    margin = (.15+scores[:, None, :]-scores[:, :, None]).relu()
    return torch.stack((aux, rank(scores, y, use)+(pairs*margin).sum()/pairs.sum().clamp_min(1)))


def replay_loss(net, traffic, empty):
    n = len(traffic["short"])
    fields = (*SHAPES, "paths", "request", "labels", "present", "target", "target_mask", "winner_mode")
    x = {}
    for k in fields:
        a, b = traffic[k], empty[k]
        if a.ndim > 1 and a.size(1) != b.size(1):
            b = torch.cat((b, b.new_zeros(len(b), a.size(1)-b.size(1), *b.shape[2:])), 1)
        x[k] = torch.cat((a, b))
    o = {k: x[k] for k in SHAPES}
    sim = {k: v[:n] for k, v in o.items()}
    with torch.autocast("cuda", dtype=torch.bfloat16, cache_enabled=False):
        enc = net.encoder(o)
        _, paths, controls, _ = net.proposal(o, enc, articulated=False)
        f = s3.live_features(net, sim, tuple(v[:n] for v in enc), traffic["short"], traffic["features"])
        clear = F.pad(empty["features"], (0, 2, 0, f.size(1)-empty["features"].size(1)), value=1.)
        heads, scores = net.scorer(x["paths"], x["request"], enc, torch.cat((f, clear)))
        present = torch.rand(n, 1, device=paths.device) >= .30
        pred, logits = net.forecast(sim, traffic["wm_condition"][:, None], present)
    wm = s3.sim_wm_loss(pred[:, 0], logits[:, 0], traffic["wm_truth"], traffic["wm_valid"])
    prop = sum(s3.proposal_loss(x, paths, controls))
    use, y = x["present"], x["labels"]
    mask = torch.arange(len(y), device=y.device) < n
    aux = s3.hydra(heads, y, use, mask)
    # Stage 3 ranks were computed with a constant court. Do not backpropagate that dummy target via KL.
    h = heads[:n]
    q = torch.cat((h[..., 4:6], torch.ones_like(h[..., 6:7]), h[..., 7:8]), -1)
    a, b, c, d = h[..., :4].unbind(-1)
    fixed = a*b*c*d*total_score(torch.ones_like(h[..., :4]), q)
    return torch.stack((prop, aux, rank(torch.cat((fixed, scores[n:])), y, use), .5*wm))


def mixed_backward(net, cf, traffic, empty):
    net.zero_grad(set_to_none=True)
    with torch.autocast("cuda", dtype=torch.bfloat16):
        out = cf_forward(net, cf)
    losses = torch.cat((cf_world_loss(cf, *out[:6]), cf_scorer_loss(cf, *out[6:])))
    losses.sum().backward()
    replay = replay_loss(net, traffic, empty)
    replay.sum().backward()
    return torch.cat((losses.detach(), replay.detach()))


def recordings(role):
    return s3.load_data(sorted((s3.OUT/role).glob("*.npz")), role, "cuda")


def c7_backward(net, data):
    ids = torch.randint(len(data["truth"]), (32,), device="cuda")
    value, count = s3.batch_loss(net, data, ids)
    loss = value/count.clamp_min(1)
    (.5*loss).backward()
    return loss.detach()


def initialize():
    net = s3.V3()
    s3.load_stage12_r0(net, torch.load(PARENT, map_location="cpu", weights_only=True))
    net.scorer.courtesy_active.fill_(True)
    with torch.no_grad():
        net.scorer.court_gain.fill_(3.)
    net.cuda().train()
    groups = [dict(params=getattr(net, name).parameters(), lr=lr)
              for name, lr in (("encoder", 1e-6), ("world", 3e-5), ("proposal", 5e-5), ("scorer", 5e-5))]
    opt = torch.optim.AdamW(groups, weight_decay=.01, fused=True)
    return net, opt


def replay_batches(folders, size, rng, traffic):
    """Shuffle shards and rows without simultaneously allocating two full road datasets."""
    paths = [p for folder in folders for p in sorted(folder.glob("*.npz"))]
    while True:
        rng.shuffle(paths)
        for start in range(0, len(paths), 32):
            data = {}
            for p in paths[start:start+32]:
                with np.load(p) as f:
                    ids = np.flatnonzero(f["agents"][:, :, -1, 6].any(1)) if traffic else slice(None)
                    for k in f.files:
                        v = torch.from_numpy(f[k][ids])
                        if traffic and k in ("paths", "labels", "request", "features", "present", "short") and v.size(1)<40:
                            v = torch.cat((v, v.new_zeros(len(v), 40-v.size(1), *v.shape[2:])), 1)
                        data.setdefault(k, []).append(v)
            pool = {k: torch.cat(v) for k, v in data.items()}
            for ids in torch.randperm(len(pool["labels"])).split(size):
                if len(ids)==size:
                    yield pool, ids


def probe(sizes):
    torch.manual_seed(0)
    rng = np.random.default_rng(0)
    net, opt = initialize()
    cf = s3.load_batch(cf_data("train"), torch.arange(sizes[0]))
    traffic = s3.load_batch(*next(replay_batches(REPLAY, sizes[1], rng, True)))
    empty = s3.load_batch(*next(replay_batches([s3.CACHE/"train"], sizes[2], rng, False)))
    c7 = recordings("train")
    torch.cuda.empty_cache()
    torch.cuda.reset_peak_memory_stats()
    torch.cuda.synchronize()
    start = time.perf_counter()
    losses = mixed_backward(net, cf, traffic, empty)
    replay = c7_backward(net, c7)
    grads = {name: torch.cat([p.grad.flatten() for p in mod.parameters() if p.grad is not None])
             for name, mod in net.named_children()}
    nonfinite = sum(int((~g.isfinite()).sum()) for g in grads.values())
    norms = {name: float(g.norm()) for name, g in grads.items()}
    torch.nn.utils.clip_grad_norm_(net.parameters(), 1., error_if_nonfinite=True)
    opt.step()
    torch.cuda.synchronize()
    info = dict(batch=[*sizes, 32], losses=losses.tolist(), c7=float(replay), nonfinite=nonfinite,
                grad_norm=norms, reserved_mib=torch.cuda.max_memory_reserved()/2**20,
                allocated_mib=torch.cuda.max_memory_allocated()/2**20, seconds=time.perf_counter()-start)
    print(info, flush=True)
    save(ROOT/"gate-v0.json", info)
    if nonfinite or min(norms.values()) <= 0 or info["reserved_mib"] > 5500:
        raise RuntimeError("V0 gradient or memory gate failed")


def checks(result, base):
    clear, ref = result["dev_empty"], base["dev_empty"]
    c7 = result["c7_val"]["minADE4"]/base["c7_val"]["minADE4"]
    cf, old = result["dev_cf"], base["dev_cf"]
    return dict(preserves_c7=c7 < 1.05,
                preserves_empty=clear["safety_legal"] >= ref["safety_legal"]-.003 and
                clear["mean_regret"] <= max(ref["mean_regret"]*1.5, .0015),
                pilot_empty=clear["safety_legal"] >= ref["safety_legal"]-.005,
                improves_cf=(cf["noncol_induced_r"] > old["noncol_induced_r"] or
                             cf["noncol_courtesy_mae"] < old["noncol_courtesy_mae"]),
                stop_c7=c7 >= 1.10)


def train(pilot, sizes):
    from .v3_stage4_eval import validation
    base = json.loads((ROOT/"baseline.json").read_text())
    run = ROOT/("pilot" if pilot else "r0_s4")
    if not pilot and not json.loads((ROOT/"pilot/gate-v1.json").read_text())["passed"]:
        raise RuntimeError("Pilot did not pass")
    run.mkdir(exist_ok=False)
    torch.manual_seed(0)
    rng = np.random.default_rng(0)
    net, opt = initialize()
    cf, dev = cf_data("train"), cf_data("dev")
    c7, val = recordings("train"), recordings("val")
    traffic = replay_batches(REPLAY, sizes[1], rng, True)
    empty = replay_batches([s3.CACHE/"train"], sizes[2], rng, False)
    epochs = 1 if pilot else 6
    steps = (len(cf["labels"])+sizes[0]-1)//sizes[0]
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs*steps)
    history = []
    print("epoch steps", steps, "replay", REPLAY, flush=True)
    for epoch in range(1, epochs+1):
        net.train()
        start = time.perf_counter()
        order = torch.randperm(len(cf["labels"]))
        if len(order) < steps*sizes[0]:
            order = torch.cat((order, order[:steps*sizes[0]-len(order)]))
        running = torch.zeros(11, device="cuda")
        replay = torch.zeros((), device="cuda")
        count = 0
        for step, ids in enumerate(order.split(sizes[0]), 1):
            losses = mixed_backward(net, s3.load_batch(cf, ids), s3.load_batch(*next(traffic)),
                                    s3.load_batch(*next(empty)))
            if (schedule.last_epoch+1) % 2 == 0:
                replay += c7_backward(net, c7)
                count += 1
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1., error_if_nonfinite=True)
            if not (losses.isfinite().all() & replay.isfinite()):
                raise ArithmeticError("Nonfinite mixed objective")
            opt.step()
            schedule.step()
            running += losses
            if step % 35 == 0:
                print(epoch, step, (running/step).tolist(), flush=True)
        result = validation(net, dev, val)
        gate = checks(result, base)
        record = dict(epoch=epoch, batch=sizes, steps=steps, losses=(running/steps).tolist(),
                      c7_replay=float(replay)/count, seconds=time.perf_counter()-start,
                      reserved_mib=torch.cuda.max_memory_reserved()/2**20, **result, **gate)
        print(record, flush=True)
        history.append(record)
        save(run/"history.json", history)
        if pilot or (gate["preserves_empty"] and gate["preserves_c7"]):
            torch.save(dict(model=net.state_dict(), stats=record), run/f"epoch-{epoch}.pt")
        if pilot:
            passed = gate["preserves_c7"] and gate["pilot_empty"] and gate["improves_cf"]
            save(run/"gate-v1.json", dict(passed=passed, **gate))
            if not passed:
                raise RuntimeError("Pilot did not pass V1")
        if gate["stop_c7"]:
            raise RuntimeError("C7 minADE4 regressed by at least 10%")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("prepare", "probe", "pilot", "train"))
    parser.add_argument("--small", action="store_true")
    args = parser.parse_args()
    torch.set_num_threads(1)
    sizes = (12, 20, 12) if args.small else (16, 24, 16)
    if args.task == "prepare":
        prepare_cf_cache()
    elif args.task == "probe":
        probe(sizes)
    else:
        train(args.task == "pilot", sizes)
