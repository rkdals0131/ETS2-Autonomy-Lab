"""Joint learning from time-split C7 observations and verified CityVec branch sets."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch.nn import functional as F

from . import v3, v4
from .v3_obs import SHAPES


def actor_batch(model, data):
    enc = model.encoder(data)
    ids = v3.relevant(data)
    future, logits, active = model.world(data, enc, ids, data["condition"][:, None])
    truth = v3.take(data["truth"], ids)
    valid = v3.take(data["valid"], ids) & active[..., None]
    return future[:, 0], logits[:, 0], truth, valid, ids


def forecast_loss(model, data):
    future, logits, truth, valid, _ = actor_batch(model, data)
    delta = future[..., :2] - truth[:, :, None]
    logstd = future[..., 4:]
    nll = (.5*(delta*(-logstd).exp()).square()+logstd).sum(-1)
    count = valid.sum(-1)
    mean = (nll*valid[:, :, None]).sum(-1)/count[..., None].clamp_min(1)
    # Mixture of trajectory likelihoods, with a proper scoring rule on the closest mode.
    logp = logits.log_softmax(-1)
    winner = (delta.norm(dim=-1)*valid[:, :, None]).sum(-1).argmin(-1)
    brier = (logp.exp()-F.one_hot(winner, v4.MODES)).square().sum(-1)
    loss = -(logp-mean*count[..., None]).logsumexp(-1)/count.clamp_min(1)
    mask = count > 0
    return ((loss+.1*brier)*mask).sum()/mask.sum().clamp_min(1)


def losses(model, real, city):
    u, winner = city["controls"], city["winner"]
    enc = model.encoder(city)
    _, _, proposed, _ = model.proposal(city, enc)
    target = v3.take(u, winner)
    error = (proposed-target[:, None]).square().mean((-1, -2))
    paths, angle = v4.rollout(city, u)
    out = model.evaluate(city, enc, paths, u, angle)
    heads, feat = out["heads"], out["features"].detach()
    passed = city["passed"].float()
    progress = city["distance"]/city["distance"].amax(1, keepdim=True).clamp_min(1.)
    value = passed*progress
    safety = torch.stack(((~v3.slow_contact(city, paths)).float(),
                          (city["measured"] <= .05).float(),
                          ((feat[..., 6]+feat[..., 7]) == 0).float(), (-.2*feat[..., 8]).exp()), -1)
    comfort = (-.15*feat[..., 10]-.6*(feat[..., 11]-1.2).relu().square()
               -.45*feat[..., 12]-.80*feat[..., 13]).exp()
    quality = torch.stack((progress, comfort, ((3-feat[..., 4])/2).clamp(0, 1), (-.5*feat[..., 14]).exp()), -1)
    # Only observed 8s outcomes are used here. No 38s value claims.
    preference = F.cross_entropy(out["scores"]*10, winner)
    return dict(world=forecast_loss(model, real)+forecast_loss(model, city),
                proposal=error.amin(-1).mean(), safety=F.binary_cross_entropy(heads[..., :4], safety),
                quality=F.mse_loss(heads[..., 4:8], quality), value=F.mse_loss(heads[..., 8], value),
                preference=preference)


def load(files, city=False):
    fields = [*SHAPES, "truth", "valid", "condition"]
    if city:
        fields.extend(("controls", "winner", "passed", "distance", "measured"))
    rows = []
    for path in files:
        with np.load(path) as f:
            if city and "winner" not in f:
                continue
            rows.append({k: torch.from_numpy(np.asarray(f[k])) for k in fields})
    if not rows:
        raise ValueError("학습 가능한 장면이 없습니다.")
    return {k: (torch.stack if city else torch.cat)([r[k] for r in rows]).to("cuda") for k in rows[0]}


def gradients(model):
    groups = dict(encoder=model.encoder, world=model.world, proposal=model.proposal,
                  scorer=model.scorer, value_head=model.scorer.value_head)
    return {name: float(torch.stack([p.grad.norm() for k, p in m.named_parameters()
                                            if p.grad is not None and not k.startswith("value_head.")]).norm()) for name, m in groups.items()}


def fit(args):
    torch.manual_seed(args.seed)
    torch.set_num_threads(1)
    args.out.mkdir(parents=True, exist_ok=False)
    city = load(sorted(args.city.glob("train*.npz")), True)
    real = load(sorted((args.real/"train").glob("*.npz")))
    model = v4.V4().cuda()
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr)
    print("parameters", sum(p.numel() for p in model.parameters()), "city", len(city["winner"]),
          "real", len(real["truth"]), flush=True)
    def sample(group, i):
        return {k: x[i] for k, x in group.items()}
    idx = (real["valid"].any(-1).sum(-1) >= 2) & (real["map"][..., 4].amax((1, 2)) > 0)
    pool = idx.nonzero().flatten()
    start = time.perf_counter()
    with (args.out/"loss.jsonl").open("x") as log:
        for step in range(args.steps+1):
            measure = step % 10 == 0 or step == args.steps
            gen = torch.Generator(device="cuda").manual_seed(args.seed if measure else args.seed+step)
            i = pool[torch.randint(len(pool), (args.batch,), generator=gen, device="cuda")]
            j = torch.randint(len(city["winner"]), (args.batch,), generator=gen, device="cuda")
            model.train(not measure)
            opt.zero_grad(set_to_none=True)
            terms = losses(model, sample(real, i), sample(city, j))
            total = sum(terms.values()) + terms["proposal"]*2
            total.backward()
            norm = torch.nn.utils.clip_grad_norm_(model.parameters(), 5., error_if_nonfinite=True)
            if measure:
                row = dict(step=step, seconds=time.perf_counter()-start, norm=float(norm),
                           gradients=gradients(model), **{k: float(x.detach()) for k, x in terms.items()})
                print(json.dumps(row, allow_nan=False), file=log, flush=True)
                print(row, flush=True)
            if step != args.steps:
                opt.step()
    torch.save(dict(architecture="v4", model=model.state_dict(), steps=args.steps, seed=args.seed),
               args.out/"last.pt")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for key in ("city", "real", "out"):
        p.add_argument("--"+key, type=Path, required=True)
    p.add_argument("--steps", type=int, default=100)
    p.add_argument("--batch", type=int, default=4)
    p.add_argument("--seed", type=int, default=421)
    p.add_argument("--lr", type=float, default=1e-4)
    fit(p.parse_args())
