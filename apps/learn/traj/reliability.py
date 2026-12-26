"""Temperature fitting on separate calibration drives and first-entry reliability on chronological holdout."""
import argparse
import json
from pathlib import Path

import torch
from . import motion_model, policy_model
from .policy_train import actor_batch, batch, load, validate


def enters(xy, corridor):
    """Within 1.75 m of the first 25 m of the current path at any future sample."""
    line = corridor[:, 30:56, :2]
    a = line[:, None, None, None, :-1]
    d = line[:, None, None, None, 1:] - a
    v = xy.unsqueeze(-2)-a
    fraction = ((v*d).sum(-1)/d.square().sum(-1).clamp_min(1e-6)).clamp(0, 1)
    return (v-fraction[..., None]*d).square().sum(-1).amin((-1, -2)) <= 1.75**2


@torch.inference_mode()
def tracks(model, root, *, conditional=False):
    rows = []
    for path in sorted(root.glob("*.npz")):
        data = load([path])
        for start in range(0, len(data["truth"]), 16):
            x = batch(data, slice(start, start+16))
            if not conditional:
                del x["condition"]
            future, logits, truth, valid, ids = actor_batch(model, x, conditional=conditional)
            corridor = x["corridor"]
            now = motion_model.take(x["agents"][:, :, -1], ids)
            use = valid.all(-1) & x["map"][..., 4].any((1, 2))[:, None]
            use &= ~enters(now[:, :, None, None, :2], corridor).squeeze(-1)
            pred = enters(future[..., :2], corridor)
            observed = enters(truth[:, :, None], corridor).squeeze(-1)
            rows.append((now[..., 4][use] < .5, logits[:, 0 if conditional else -1][use], pred[use], observed[use]))
    return tuple(torch.cat(x) for x in zip(*rows))


def statistics(p, y):
    q = p.double().clamp(1e-6, 1-1e-6)
    return dict(n=len(y), predicted=float(p.mean()), actual=float(y.float().mean()),
                brier=float((p.double()-y.double()).square().mean()),
                nll=float(-torch.where(y, q.log(), torch.log1p(-q)).mean()))


def reliability(rows, temperatures):
    stationary, logits, enters_mode, actual = rows
    result = {}
    for i, label in enumerate(("stopped", "moving")):
        mask = stationary if not i else ~stationary
        if not mask.any():
            continue
        p = ((logits[mask]/temperatures[i]).softmax(-1)*enters_mode[mask]).sum(-1)
        y = actual[mask]
        bins = (p*10).long().clamp_max(4)
        result[label] = dict(total=statistics(p, y), bins={
            str(j*10): statistics(p[bins == j], y[bins == j]) for j in range(5) if (bins == j).any()})
    return result


def fit_temperature(rows):
    grid = [.25, .5, .75, 1., 1.5, 2., 4.]
    stats = {t: reliability(rows, [t, t]) for t in grid}
    temperatures = []
    for key in ("stopped", "moving"):
        if key not in stats[1.]:
            temperatures.append(1.)
            continue
        base = stats[1.][key]["total"]
        candidates = {1.: base["brier"]}
        for t, result in stats.items():
            row = result[key]["total"]
            if row["nll"] < base["nll"] and row["brier"] < base["brier"]:
                candidates[t] = row["brier"]
        temperatures.append(min(candidates, key=candidates.get))
    return temperatures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("data", type=Path)
    parser.add_argument("--calibrated", type=Path)
    args = parser.parse_args()
    state = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    model = policy_model.PolicyModel.from_checkpoint(state).cuda().eval()
    temperature = model.world.temperature.clone()
    model.world.temperature.fill_(1.)
    result = {}
    if args.calibrated:
        rows = tracks(model, args.data/"cal")
        temperature = temperature.new_tensor(fit_temperature(rows))
        result["cal"] = dict(before=reliability(rows, [1., 1.]), after=reliability(rows, temperature))
        state["model"]["world.temperature"] = temperature.cpu()
        with args.calibrated.open("xb") as f:
            torch.save(state, f)
    result["temperature"] = temperature.tolist()
    holdout = load(sorted((args.data/"holdout").glob("*.npz")))
    result["trajectory"] = {"before": validate(model, holdout, 32)}
    model.world.temperature.copy_(temperature)
    result["trajectory"]["after"] = validate(model, holdout, 32)
    model.world.temperature.fill_(1.)
    for mode in ("prior", "conditional_diagnostic"):
        test = tracks(model, args.data/"holdout", conditional=mode != "prior")
        result[mode] = dict(before=reliability(test, [1., 1.]), after=reliability(test, temperature))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
