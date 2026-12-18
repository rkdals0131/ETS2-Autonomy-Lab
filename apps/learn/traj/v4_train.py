"""Chronological World pretraining and verified CityVec joint supervision."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn import functional as F

from . import v3, v4
from .v3_obs import SHAPES


def actor_batch(model, data, *, conditional=True):
    enc = model.encoder(data)
    ids = v3.relevant(data)
    plans = data["condition"][:, None] if conditional else None
    future, logits, active = model.world(data, enc, ids, plans)
    truth = v3.take(data["truth"], ids)
    valid = v3.take(data["valid"], ids) & active[..., None]
    return future[:, 0], logits, truth, valid, ids


def forecast_terms(model, data, *, conditional=True):
    future, logits, truth, valid, _ = actor_batch(model, data, conditional=conditional)
    delta = future[..., :2] - truth[:, :, None]
    logstd = future[..., 4:]
    nll = (.5*(delta*(-logstd).exp()).square()+logstd).sum(-1) + np.log(2*np.pi)
    count = valid.sum(-1)
    trajectory = (nll*valid[:, :, None]).sum(-1)
    logp = logits.log_softmax(-1)
    winner = (delta.norm(dim=-1)*valid[:, :, None]).sum(-1).argmin(-1)
    brier = (logp.exp()-F.one_hot(winner, v4.MODES)[:, None]).square().sum(-1)
    loss = -(logp-trajectory[:, None]).logsumexp(-1)/count[:, None].clamp_min(1)
    mask = (count > 0)[:, None]
    return (loss*mask).sum((0, 2)), (brier*mask).sum((0, 2)), mask.sum()


def forecast_loss(model, data):
    nll, brier, count = forecast_terms(model, data)
    return (nll+.1*brier).mean()/count.clamp_min(1)


def coverage_loss(proposed, targets, passed):
    """Greedy one-to-one assignment. Each verified trajectory uses a distinct query."""
    cost = torch.cdist(proposed.flatten(2), targets.flatten(2)).square()/targets[0, 0].numel()
    remaining = cost.detach().masked_fill(~passed[:, None], torch.inf)
    loss = cost.new_zeros(())
    for _ in range(targets.size(1)):
        best, pair = remaining.flatten(1).min(1)
        loss = loss + (cost.flatten(1).gather(1, pair[:, None]).squeeze(1)*best.isfinite()).sum()
        remaining.scatter_(1, (pair//targets.size(1))[:, None, None].expand(-1, 1, targets.size(1)), torch.inf)
        remaining.scatter_(2, (pair%targets.size(1))[:, None, None].expand(-1, proposed.size(1), 1), torch.inf)
    return loss/passed.sum().clamp_min(1)


def labels(city, feat):
    passed = city["passed"]
    clean = (city["collisions"] == 0) & (city["red"] == 0)
    eligible = torch.where(passed.any(1, keepdim=True), passed, clean)
    distance = city["distance"].float()
    goal = distance.masked_fill(~eligible, 0).amax(1, keepdim=True)
    progress = torch.where(goal > 1e-3, (distance/goal.clamp_min(1e-3)).clamp(0, 1), 0.)
    signal = (city["red"] == 0) & (feat[..., 6] == 0) & (feat[..., 7] == 0)
    safety = torch.stack(((city["collisions"] == 0).float(), (city["measured"] <= .05).float(),
                          signal.float(), (-.2*feat[..., 8]).exp()), -1)
    comfort = (-.15*feat[..., 10]-.6*(feat[..., 11]-1.2).relu().square()
               -.45*feat[..., 12]-.80*feat[..., 13]).exp()
    comfort = (comfort-.2*(city["emergencies"] > 0)).clamp_min(0.)
    quality = torch.stack((progress, comfort, ((3-feat[..., 4])/2).clamp(0, 1), (-.5*feat[..., 14]).exp()), -1)
    return safety, quality


def ranking(scores, safety, quality, city, predicted_value):
    """Regress score gaps. Compare both styles only for paired, measured futures."""
    valid = city["return_valid"].all(-1)
    value = city["returns"].mean(-1)
    value_loss = ((predicted_value-value).square()*valid).sum()/valid.sum().clamp_min(1)
    target = v3.total_score(safety, quality, value, 2.)
    # A witnessed violation establishes a zero score even if the branch stopped early.
    known = valid | (safety[..., :3] == 0).any(-1)
    pairs = (known[:, :, None] & known[:, None, :]).triu(1)
    error = scores-target
    gap = error[:, :, None]-error[:, None, :]
    loss = F.smooth_l1_loss(gap, torch.zeros_like(gap), beta=.1, reduction="none")
    return value_loss, (loss*pairs).sum()/pairs.sum().clamp_min(1)


def planner_loss(terms):
    return 3*terms["proposal"] + terms["safety"] + terms["quality"] + terms["value"] + terms["preference"]


def selection(row, baseline):
    if row["holdout_nll"] > baseline + .05:
        return float("inf")
    return row["val_planner"]


def losses(model, real, city):
    u = city["controls"]
    enc = model.encoder(city)
    proposed = model.proposal(city, enc)[2]
    paths, angle = v4.rollout(city, u)
    out = model.evaluate(city, enc, paths, u, angle)
    heads = out["heads"]
    safety, quality = labels(city, out["features"].detach())
    # An incomplete rollout can establish a violation, never an all-clear.
    known = city["completed"][..., None] | (safety == 0)
    bce = F.binary_cross_entropy(heads[..., :4], safety, reduction="none")
    complete = city["completed"]
    value, preference = ranking(out["scores"], safety, quality, city, heads[..., 8])
    terms = dict(
                proposal=coverage_loss(proposed, u, city["passed"]),
                safety=(bce*known).sum()/known.sum().clamp_min(1),
                quality=((heads[..., 4:8]-quality).square().mean(-1)*complete).sum()/complete.sum().clamp_min(1),
                value=value, preference=preference)
    if real is not None:
        terms["world"] = .95*forecast_loss(model, real)+.05*forecast_loss(model, city)
    return terms


def load(files, role=None):
    fields = [*SHAPES, "truth", "valid", "condition"]
    if role:
        from .v3_stage4_collect import check_split
        fields.extend(("controls", "returns", "return_valid", "passed", "distance", "measured",
                       "collisions", "red", "emergencies", "completed"))
    rows = []
    for path in files:
        with np.load(path) as f:
            if role:
                check_split(role, str(f["strip"]))
            rows.append({k: torch.from_numpy(np.asarray(f[k])) for k in fields})
    if not rows:
        raise ValueError("학습 가능한 장면이 없습니다.")
    return {k: (torch.stack if role else torch.cat)([r[k] for r in rows]) for k in rows[0]}


def batch(data, i):
    return {k: x[i].cuda() for k, x in data.items()}


def parameter_groups(model):
    groups = dict(encoder=model.encoder, world=model.world, proposal=model.proposal,
                  scorer=model.scorer, value_head=model.scorer.value_head)
    return {name: [p for k, p in m.named_parameters() if not k.startswith("value_head.")]
            for name, m in groups.items()}


def gradients(model):
    return {k: float(torch.stack([p.grad.norm() for p in group if p.grad is not None]).norm())
            for k, group in parameter_groups(model).items() if any(p.grad is not None for p in group)}


@torch.inference_mode()
def validate(model, data, size):
    model.eval()
    totals = torch.zeros(3, device="cuda")
    for i in range(0, len(data["truth"]), size):
        nll, brier, count = forecast_terms(model, batch(data, slice(i, i+size)), conditional=False)
        totals += torch.stack((nll[0], brier[0], count))
    if totals[2] == 0:
        raise ValueError("홀드아웃에 유효한 주변차가 없습니다.")
    return dict(holdout_nll=float(totals[0]/totals[2]), holdout_brier=float(totals[1]/totals[2]))


@torch.inference_mode()
def validate_city(model, data, size):
    model.eval()
    totals = {}
    n = len(data["passed"])
    for i in range(0, n, size):
        x = batch(data, slice(i, i+size))
        terms = losses(model, None, x)
        terms["planner"] = planner_loss(terms)
        for key, loss in terms.items():
            totals[key] = totals.get(key, 0.) + loss*len(x["passed"])
    return {"val_"+k: float(v/n) for k, v in totals.items()}


def fit(args):
    torch.manual_seed(args.seed)
    torch.set_num_threads(1)
    joint = args.stage == "joint"
    if joint:
        city, val = (load(sorted(args.city.glob(role+"-*.npz")), role) for role in ("train", "val"))
    train = sorted((args.real/"train").glob("*.npz"))
    # Early stopping for pretraining uses the last training drive only.
    monitor = sorted((args.real/"holdout").glob("*.npz")) if joint else [train.pop()]
    real, holdout = load(train), load(monitor)
    model = v4.V4()
    if args.resume:
        state = torch.load(args.resume, map_location="cpu", weights_only=True)
        if not state.get("motion_version"):
            raise ValueError("현재 속도 기준으로 학습한 World 체크포인트가 필요합니다.")
        model.load_state_dict(state["model"])
        model.world.temperature.fill_(1.)
    model.cuda()
    groups = parameter_groups(model)
    if not joint:
        groups = {k: groups[k] for k in ("encoder", "world")}
    # Preserve the pretrained forecast during the first planner updates.
    opt = torch.optim.AdamW([
        dict(params=params, lr=args.lr * (.001 if joint and args.resume and k in ("encoder", "world") else 1.))
        for k, params in groups.items()])
    args.out.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    steps, best = 0, float("inf")
    size = args.batch or (4 if joint else 32)
    n = len(real["truth"])
    per_epoch = (n+size-1)//size
    epochs = (args.steps+per_epoch-1)//per_epoch if joint else args.epochs
    with (args.out/"loss.jsonl").open("x") as log:
        def record(row):
            row.update(step=steps, seconds=time.perf_counter()-start)
            print(json.dumps(row, allow_nan=False), file=log, flush=True)

        def checkpoint(name):
            torch.save(dict(architecture="v4", motion_version=2, model=model.state_dict(),
                            stage=args.stage, steps=steps, seed=args.seed, monitor="holdout" if joint else "train-last"), args.out/name)

        initial = validate(model, holdout, 32)
        baseline = initial["holdout_nll"]
        if joint:
            initial.update(validate_city(model, val, size))
        record(dict(epoch=0, **initial))
        for epoch in range(1, epochs+1):
            for idx in torch.randperm(n).split(size):
                model.train()
                opt.zero_grad(set_to_none=True)
                x = batch(real, idx)
                if joint:
                    terms = losses(model, x, batch(city, torch.randint(len(city["passed"]), (len(idx),))))
                    total = .1*terms["world"] + planner_loss(terms)
                else:
                    nll, brier, count = forecast_terms(model, x)
                    terms = dict(prior_nll=nll[-1]/count.clamp_min(1), conditional_nll=nll[0]/count.clamp_min(1))
                    total = (nll+.1*brier).mean()/count.clamp_min(1)
                total.backward()
                norms = {k: torch.nn.utils.clip_grad_norm_(group, 1., error_if_nonfinite=True)
                         for k, group in groups.items()}
                opt.step()
                steps += 1
                last_step = joint and steps == args.steps
                evaluate = last_step or (steps % 50 == 0 if joint else steps % per_epoch == 0)
                if steps == 1 or steps % 10 == 0 or evaluate:
                    raw = {k: float(x) for k, x in norms.items()}
                    clipped = {k: min(x, 1.) for k, x in raw.items()}
                    denominator = max(sum(clipped.values()), 1e-12)
                    row = dict(epoch=epoch, norm=sum(x*x for x in raw.values())**.5, gradients=raw,
                               grad_share={k: x/denominator for k, x in clipped.items()},
                               **{k: float(x.detach()) for k, x in terms.items()})
                    if evaluate:
                        row.update(validate(model, holdout, 32))
                        if joint:
                            row.update(validate_city(model, val, size))
                        metric = selection(row, baseline) if joint else row["holdout_nll"]
                        if metric < best:
                            best = metric
                            checkpoint("best.pt")
                    record(row)
                if last_step:
                    break
        checkpoint("last.pt")
    if not np.isfinite(best):
        raise RuntimeError("No checkpoint within the prior NLL budget")
    print(args.stage, steps, "best planner" if joint else "best prior NLL", best, "seconds", time.perf_counter()-start)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--stage", choices=("world", "joint"), required=True)
    for key in ("real", "out"):
        p.add_argument("--"+key, type=Path, required=True)
    p.add_argument("--city", type=Path)
    p.add_argument("--resume", type=Path)
    p.add_argument("--epochs", type=int, default=16)
    p.add_argument("--steps", type=int, default=100)
    p.add_argument("--batch", type=int)
    p.add_argument("--seed", type=int, default=421)
    p.add_argument("--lr", type=float, default=1e-4)
    args = p.parse_args()
    if args.stage == "joint" and not args.city:
        p.error("--stage joint requires --city")
    fit(args)
