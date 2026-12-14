"""P0 forecasts and perturbations. Score the original TrafficNet vehicle-time population."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

from . import train_interaction as old
from .v3 import Forecast, local
from .v3_obs import P0_SHAPES
from .v3_recordings import ROOT, OUT
from .v3_train import load_data


def alternatives(path):
    # Keep measured heading, perturb speed by +/-1 m/s², integrate the difference.
    t = torch.arange(1, 17, device=path.device)*.5
    x, y, yaw, v = path.unbind(-1)
    plans = [path, path]
    for delta in (-t, t):
        speed = (v+delta).clamp_min(0)
        ds = (speed-v)*.5
        plans.append(torch.stack((x+(ds*yaw.cos()).cumsum(-1), y+(ds*yaw.sin()).cumsum(-1), yaw, speed), -1))
    return torch.stack(plans, 1)


def measures(x, future, logits, baselines, steps):
    # Include a vehicle if its endpoint was observed, averaging only measured steps up to it.
    valid = x["valid"][..., :steps]
    mask = valid[..., -1].bool()
    truth = x["truth"][..., :steps, :]
    agents = x["agents"][:, :31, -1]
    speed = agents[..., 4]
    t = torch.arange(1, steps+1, device=truth.device)*.5
    cv = agents[..., None, :2] + agents[..., None, 7:9]*t[:, None]
    prob = logits.softmax(-1)
    xy = future[..., :steps, :2]
    end = xy[:, 0, ..., -1, :]
    top = prob[:, 0].argmax(-1, keepdim=True)
    spread = (end-end.roll(1, dims=-2)).norm(dim=-1).mean(-1)
    errors = (xy-truth[:, None, :, None, :, :2]).norm(dim=-1)
    count = valid.sum(-1).clamp_min(1.)
    ade = (errors*valid[:, None, :, None]).sum(-1)/count[:, None, :, None]
    fde = errors[:, 0, ..., -1]
    metrics = dict(minADE=ade[:, 0].amin(-1), top1ADE=ade[:, 0].gather(-1, top).squeeze(-1),
                   meanADE=ade[:, 0].mean(-1), minFDE=fde.amin(-1),
                   top1FDE=fde.gather(-1, top).squeeze(-1), spread=spread,
                   masked_minADE=ade[:, 1].amin(-1),
                   masked_top1ADE=ade[:, 1].gather(-1, prob[:, 1].argmax(-1, keepdim=True)).squeeze(-1))
    for label, preds in [("constant", [cv]), ("TrafficNet", baselines)]:
        if not preds or preds[0].shape[-2] < steps:
            continue
        d = (torch.stack(preds)[..., :steps, :2]-truth[..., :2]).norm(dim=-1).mean(0)
        metrics[label+"_ADE"] = (d*valid).sum(-1)/count
        metrics[label+"_FDE"] = d[..., -1]
    expected = (prob[..., None]*xy[..., -1, :]).sum(-2)
    for i, label in enumerate(("masked", "brake", "accelerate"), 1):
        metrics[label+"_shift"] = (expected[:, i]-expected[:, 0]).norm(dim=-1)
    metrics["brake_accel_shift"] = (expected[:, 2]-expected[:, 3]).norm(dim=-1)
    # Strata use observed tracks only for reporting, never for conditioning.
    heading = x["poses"][:, 5:36, 2]
    final = local(truth[..., -1, :2]-truth[..., -3, :2], heading)
    turning = (final.norm(dim=-1) > 2) & (torch.atan2(final[..., 1], final[..., 0]).abs() > torch.pi/6)
    junctions = x["map_attr"][..., 5].bool()
    near_junction = torch.cdist(agents[..., :2], x["poses"][:, 37:133, :2]).masked_fill(
        ~junctions[:, None], torch.inf).amin(-1) < 15
    groups = dict(all=mask, turning=turning & valid[..., -3].bool(),
                  braking=speed-truth[..., -1, 2] >= 2., junction=near_junction,
                  behind=x["behind"].bool(), near=agents[..., :2].norm(dim=-1) < 30)
    names = list(metrics)
    m = torch.stack(list(metrics.values()), -1)
    values = torch.cat((torch.ones_like(m[..., :1]), m), -1)
    return {label: ((use & mask)[..., None]*values).sum((0, 1)).double()
            for label, use in groups.items()}, names


@torch.inference_mode()
def evaluate(args):
    state = torch.load(args.run/"best.pt", map_location="cpu", weights_only=True)
    net = Forecast()
    net.load_state_dict(state["model"])
    net.cuda().eval()
    nets = [old.load(args.baseline/f"scene-linked-{i}", "cuda")[0] for i in range(3)]
    totals = {}
    names = {}
    counts = {}
    for path in sorted((args.root/args.role).glob("*.npz")):
        if path.stem in state["train"] or (args.role != "val" and path.stem in state["val"]):
            raise ValueError(f"Recording used in fit: {path}")
        x = load_data([path], args.role, "cuda")
        legacy, _ = old.read_drives([args.baseline/"paired-input"/path.name], "cuda")
        counts[path.stem] = len(x["truth"])
        for ids in torch.arange(len(x["truth"]), device="cuda").split(32):
            obs = {k: x[k][ids] for k in P0_SHAPES}
            paths = alternatives(x["condition"][ids])
            present = (torch.arange(4, device="cuda") != 1).expand(len(ids), -1)
            with torch.autocast("cuda", dtype=torch.bfloat16):
                future, logits = net(obs, paths, present)
            comparisons = [old.predict(model, legacy, ids)[:, 1:, :, :2] for model in nets]
            obs.update({k: x[k][ids] for k in ("truth", "valid", "behind")})
            for steps in (8, 16):
                groups, names[steps] = measures(obs, future, logits, comparisons, steps)
                for group, sums in groups.items():
                    key = steps, group
                    totals[key] = totals.get(key, 0)+sums
    result = dict(epoch=state["epoch"], recordings=counts)
    for (steps, group), vector in totals.items():
        n, *sums = vector.tolist()
        values = {key: v/n for key, v in zip(names[steps], sums)} if n else {}
        result.setdefault(f"{steps//2}s", {})[group] = dict(n=int(n), **values)
    print(args.role, result["4s"]["all"], flush=True)
    (args.run/(args.role+".json")).write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=("val", "dev", "regression"))
    parser.add_argument("--root", type=Path, default=OUT)
    parser.add_argument("--run", type=Path, default=OUT/"fit")
    parser.add_argument("--baseline", type=Path, default=ROOT)
    evaluate(parser.parse_args())
