"""Learn residual preferences over a joint lane and acceleration lattice.

Policy input is computed solely by actions.observe. Counterfactual future tracks
are reserved for the training target and offline evaluation. No driver labels.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import numpy as np
import torch
from torch import nn

from . import actions, scorer

HIT, RULE, PROGRESS, HEADWAY, COMFORT, LOSS, BRAKE, JERK, RED = range(9)


def value(outcome):
    # Meter of truck progress versus a meter lost by another vehicle;
    # use the existing scorer's headway and comfort penalties.
    return outcome[..., PROGRESS] - outcome[..., LOSS] - outcome[..., HEADWAY] - outcome[..., COMFORT]


def feasible(outcome):
    return (outcome[..., HIT] == 0) & (outcome[..., RULE] == 0)


def admissible(outcome, start):
    """Prefer a contact-free, rule-compliant proposal when one exists.
    Otherwise every legal proposal predicts a contact. A hard brake can cause
    the very rear collision that is common to these proposals.
    """
    legal = outcome[:, RULE] == 0
    clear = feasible(outcome)
    nonempty = np.logical_or.reduceat(clear, start)
    return np.where(np.repeat(nonempty, np.diff(np.r_[start, len(clear)])), clear, legal)


def network(inputs, outputs=1):
    model = nn.Sequential(nn.Linear(inputs, 64), nn.SiLU(), nn.Linear(64, 64), nn.SiLU(), nn.Linear(64, outputs))
    # Start at the known part of the ranking before estimating other cars' costs.
    nn.init.zeros_(model[-1].weight)
    nn.init.zeros_(model[-1].bias)
    return model


class Batch:
    def __init__(self, paths):
        arrays = [dict(np.load(path)) for path in paths]
        self.relative = bool(arrays[0].get("relative", False))
        for k in ("frames", "obs", "live", "reaction", "replay"):
            setattr(self, k, np.concatenate([a[k] for a in arrays]))
        count = self.frames[:, 1].astype(int)
        self.start = np.cumsum(count) - count
        self.owner = np.repeat(np.arange(len(count)), count)
        self.n = len(count)
        self.idx = np.arange(len(self.obs))
        side, first, second = self.obs[:, :3].T
        self.side = side != 0.
        self.constant = ~self.side & (first == second)
        self.max_brake = self.constant & (first == actions.ACTIONS.min())

    def pick(self, values, mask):
        # The first feasible maximizer, or maximum braking on the current lane.
        active = np.where(mask, values, -np.inf)
        best = np.maximum.reduceat(active, self.start)
        chosen = np.where(np.isfinite(best[self.owner]), active == best[self.owner], self.max_brake)
        return np.minimum.reduceat(np.where(chosen, self.idx, len(self.idx)), self.start)

    def choices(self, model=None):
        safe = feasible(self.live)
        actual = feasible(self.reaction)
        current = value(self.live)
        oracle = value(self.reaction)
        allowed = admissible(self.live, self.start)
        selections = {}
        for name, mask in (("constant", self.constant), ("speed", ~self.side), ("joint", True)):
            selections["current_" + name] = self.pick(current, safe & mask)
            selections["oracle_" + name] = self.pick(oracle, actual & mask)
        selections["oracle_filtered"] = self.pick(oracle, actual & safe)
        selections["oracle_replay"] = self.pick(value(self.replay), feasible(self.replay))
        selections["analytic"] = self.pick(current, allowed)
        # Keep the same choices even for the oracle. Break ties between
        # realized contacts by utility when none can avoid contact.
        clear = actual & allowed
        can_avoid = np.logical_or.reduceat(clear, self.start)[self.owner]
        selections["oracle_allowed"] = self.pick(oracle, np.where(can_avoid, clear, allowed))
        if model is not None:
            learned = rank(model, self.obs, self.live)
            selections["learned"] = self.pick(learned, self.live[:, RULE] == 0)
            selections["learned_filtered"] = self.pick(learned, safe)
            selections["restricted"] = self.pick(learned, allowed)
            if (model[0] if isinstance(model, list) else model)[-1].out_features == 3:
                selections["traffic"] = self.pick(rank(model, self.obs, self.live, traffic=True), allowed)
        return selections

    def results(self, model=None):
        selections = self.choices(model)
        base = selections["current_joint"]
        anchor = self.reaction[selections["analytic"], HIT]
        result = dict(scenes=self.n, candidates=len(self.obs),
                      with_side=int(np.logical_or.reduceat(self.side, self.start).sum()),
                      without_safe=int((~np.logical_or.reduceat(feasible(self.live), self.start)).sum()),
                      changed_contact=int((self.reaction[:, HIT] != self.replay[:, HIT]).sum()),
                      changed_teacher=int(np.sum(selections["oracle_replay"] != selections["oracle_joint"])))
        for k, choice in selections.items():
            out = self.reaction[choice]
            v0 = self.frames[:, 2]
            result[k] = dict(contact=int(out[:, HIT].sum()), replay_contact=int(self.replay[choice, HIT].sum()),
                             new_contact=int(((out[:, HIT] > 0) & (anchor == 0)).sum()),
                             avoided=int(((out[:, HIT] == 0) & (anchor > 0)).sum()),
                             rule=int(out[:, RULE].sum()), red=int(out[:, RED].sum()), progress=out[:, PROGRESS].mean(),
                             side=int(self.side[choice].sum()), changed=int(np.sum(choice != base)),
                             standing=int(((v0 < .3) & (out[:, PROGRESS] < 1.)).sum()),
                             brake=int((self.obs[choice, 1] <= -3).sum()),
                             jerk=out[:, JERK].mean(), follower_brake=out[:, BRAKE].mean(),
                             follower_p95=np.percentile(out[:, BRAKE], 95), lost=out[:, LOSS].mean(),
                             headway=out[:, HEADWAY].mean(), comfort=out[:, COMFORT].mean())
        return result


def prior(outcome):
    # The agent already knows its own progress and control effort. Only the
    # interaction cost needs prediction. Compress headway for recoverable errors.
    return outcome[..., PROGRESS] - outcome[..., COMFORT] - np.log1p(outcome[..., HEADWAY])


def fit(batch, epochs, seed, device, use_context=True, replay=False):
    """Listwise distillation over all admissible actions, not a best-path clone."""
    torch.manual_seed(seed)
    features = batch.obs if use_context else batch.obs[:, :-24]
    model = network(features.shape[1]).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=.003)
    teacher = batch.replay if replay else batch.reaction
    valid = feasible(teacher)
    usable = np.logical_or.reduceat(valid, batch.start)
    count = batch.frames[:, 1].astype(int)
    col = np.arange(count.max())
    index = batch.start[:, None] + col
    mask = (col < count[:, None]) & (batch.live[np.minimum(index, len(valid)-1), RULE] == 0)
    index = torch.as_tensor(np.where(mask, index, 0)[usable], device=device)
    mask = torch.as_tensor(mask[usable], device=device)
    x = torch.as_tensor(features, dtype=torch.float32, device=device)
    target = torch.as_tensor(np.where(valid, value(teacher), -np.inf), device=device)[index]
    dist = target.masked_fill(~mask, -torch.inf).softmax(1)
    known = torch.as_tensor(prior(batch.live), device=device)[index]
    for _ in range(epochs):
        for ids in torch.randperm(len(index), device=device).split(256):
            logits = model(x[index[ids]]).squeeze(-1) + known[ids]
            loss = nn.functional.cross_entropy(logits.masked_fill(~mask[ids], -1e5), dist[ids])
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
    return model.cpu().eval()


def fit_effects(batch, epochs, seed, device):
    """Distill only the unknown consequences of the action. A change of lane
    cannot earn extra distance from an unconstrained residual on an empty road.
    """
    torch.manual_seed(seed)
    model = network(batch.obs.shape[1], 3).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=.003)
    x = torch.as_tensor(batch.obs, device=device)
    # RMS distance shortfall instead of squared metres. Last target is the
    # total (positive) distance that the following traffic is predicted to lose.
    y = torch.as_tensor(batch.reaction[:, [HIT, HEADWAY, LOSS]], device=device)
    y[:, 1] = y[:, 1].sqrt()
    for _ in range(epochs):
        for ids in torch.randperm(len(x), device=device).split(4096):
            pred = model(x[ids])
            loss = nn.functional.binary_cross_entropy_with_logits(pred[:, 0], y[ids, 0])
            loss = loss + nn.functional.smooth_l1_loss(nn.functional.softplus(pred[:, 1:]), y[ids, 1:])
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
    return model.cpu().eval()


def load(weights):
    data = torch.load(weights, map_location="cpu", weights_only=True)
    relative = "relative" in data
    if relative:
        data = data["relative"]
    model = network(data["0.weight"].shape[1], data["4.weight"].shape[0])
    model.load_state_dict(data)
    model.relative = relative
    return model.eval()


@torch.inference_mode()
def rank(model, obs, live, traffic=False):
    if isinstance(model, list):
        return np.mean([rank(m, obs, live, traffic) for m in model], axis=0)
    inputs = torch.from_numpy(obs[:, :model[0].in_features])
    scores = torch.cat([model(batch) for batch in inputs.split(4096)])
    if scores.shape[1] == 1:
        if traffic:
            raise ValueError("Traffic delay requires an effects model")
        return prior(live) + scores[:, 0].numpy()
    p = scores[:, 0].sigmoid().numpy()
    gap, lost = nn.functional.softplus(scores[:, 1:]).numpy().T
    if traffic:
        return value(live) - lost
    return live[:, PROGRESS] - live[:, COMFORT] - scorer.Weights().collide * p - gap**2 - lost


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--train", nargs="+", type=Path)
    ap.add_argument("--val", nargs="+", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--evaluate", nargs="+", type=Path)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--ablate", action="store_true")
    ap.add_argument("--effects", action="store_true", help="learn contact, shortfall and follower delay separately")
    ap.add_argument("--ensemble", action="store_true", help="also evaluate the mean ranking of --evaluate checkpoints")
    args = ap.parse_args()
    torch.set_num_threads(1)
    args.out.mkdir(parents=True, exist_ok=True)
    weights = args.evaluate or []
    if not weights:
        train = Batch(args.train)
        if train.relative and not args.effects:
            ap.error("relative motion inputs train the effects heads with --effects")
        print("training scenes", train.n, "candidates", len(train.obs), flush=True)
        names = ["interaction", "replay", "no_context"] if args.ablate else ["interaction"]
        for name in (["effects"] if args.effects else names):
            t = time.perf_counter()
            if name == "effects":
                model = fit_effects(train, args.epochs, args.seed, args.device)
            else:
                model = fit(train, args.epochs, args.seed, args.device, name != "no_context", name == "replay")
            path = args.out / f"{name}-{args.seed}.pt"
            state = model.state_dict()
            torch.save({"relative": state} if train.relative else state, path)
            weights.append(path)
            print(path, "seconds", round(time.perf_counter()-t, 2), flush=True)
        if args.device == "cuda":
            print("training peak MiB", round(torch.cuda.max_memory_allocated()/2**20, 1), flush=True)
    models = [load(file) for file in weights]
    for path in args.val:
        batch = Batch([path])
        if any(m.relative != batch.relative for m in models):
            ap.error("use the same --relative inputs for the evaluation data and checkpoints")
        result = batch.results()
        for file, model in zip(weights, models):
            r = batch.results(model)
            result[file.stem] = r["learned"]
            result[file.stem + "_filtered"] = r["learned_filtered"]
            for name in ("restricted", "traffic"):
                if name in r:
                    result[file.stem + "_" + name] = r[name]
        if args.ensemble:
            r = batch.results(models)
            result["ensemble"] = r["learned"]
            result["ensemble_filtered"] = r["learned_filtered"]
            for name in ("restricted", "traffic"):
                if name in r:
                    result[name] = r[name]
        report = args.out / (path.stem + ".json")
        report.write_text(json.dumps(result, indent=2, default=float) + "\n", encoding="utf8")
        print(report, flush=True)


if __name__ == "__main__":
    main()
