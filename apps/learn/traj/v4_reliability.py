"""Temperature fitting on training tracks and first-entry reliability on chronological holdout."""
import argparse
import json
from pathlib import Path

import torch
from . import v3, v4
from .v4_train import actor_batch, load


def enters(xy, corridor):
    """Within 1.75 m of the first 25 m of the current path at any future sample."""
    line = corridor[:, 30:56, :2]
    a = line[:, None, None, None, :-1]
    d = line[:, None, None, None, 1:] - a
    v = xy.unsqueeze(-2)-a
    fraction = ((v*d).sum(-1)/d.square().sum(-1).clamp_min(1e-6)).clamp(0, 1)
    return (v-fraction[..., None]*d).square().sum(-1).amin((-1, -2)) <= 1.75**2


@torch.inference_mode()
def tracks(model, root):
    rows = []
    for path in sorted(root.glob("*.npz")):
        data = load([path])
        for start in range(0, len(data["truth"]), 16):
            batch = {k: v[start:start+16] for k, v in data.items()}
            future, logits, truth, valid, ids = actor_batch(model, batch)
            corridor = batch["corridor"]
            now = v3.take(batch["agents"][:, :, -1], ids)
            use = valid.all(-1) & batch["map"][..., 4].any((1, 2))[:, None]
            use &= ~enters(now[:, :, None, None, :2], corridor).squeeze(-1)
            pred = enters(future[..., :2], corridor)
            observed = enters(truth[:, :, None], corridor).squeeze(-1)
            rows.append((now[..., 4][use] < .5, logits[use], pred[use], observed[use]))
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("data", type=Path)
    parser.add_argument("--calibrated", type=Path)
    args = parser.parse_args()
    state = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    model = v4.V4().cuda().eval()
    model.load_state_dict(state["model"])
    temperature = model.world.temperature.clone()
    model.world.temperature.fill_(1.)
    if args.calibrated:
        rows = tracks(model, args.data/"train")
        grid = [.25, .5, .75, 1., 1.5, 2., 4.]
        stats = [reliability(rows, [t, t]) for t in grid]
        for i, key in enumerate(("stopped", "moving")):
            if key in stats[0]:
                temperature[i] = grid[min(range(len(grid)), key=lambda j: stats[j][key]["total"]["brier"])]
        state["model"]["world.temperature"] = temperature.cpu()
        with args.calibrated.open("xb") as f:
            torch.save(state, f)
    test = tracks(model, args.data/"holdout")
    print(json.dumps(dict(temperature=temperature.tolist(), before=reliability(test, [1., 1.]),
                          after=reliability(test, temperature)), indent=2))


if __name__ == "__main__":
    main()
