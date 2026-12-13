"""Fit only the final v2 score weights to paired city executions."""
import argparse
import gzip
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from . import scorer, v2, v2_data


def execution(folder, start, seconds):
    metrics = json.loads((folder/"metrics.json").read_text())
    with gzip.open(folder/"episode.jsonl.gz") as stream:
        rows = [[r["t"], *r["ego"][2:5]] for r in map(json.loads, stream) if r["t"] >= start-1e-6]
    if metrics["end_reason"] == "arrived" and metrics["sim_s"] < start + seconds - 1e-6:
        return None
    if not rows or abs(rows[0][0]-start) > 1e-6 or abs(rows[-1][0]-start-seconds) > 1e-6:
        raise ValueError(f"incomplete branch window at {folder}")
    t, yaw, speed, a = np.asarray(rows).T
    dt = np.diff(t)
    v = .5*(speed[1:]+speed[:-1])
    lat = v*np.diff(np.unwrap(yaw))/dt
    jerk = np.diff(a)/dt
    w = scorer.Weights()
    comfort = w.accel*a[1:]**2 + w.lat*lat**2 + w.jerk*jerk**2
    return [metrics["collisions"], metrics["red_violations"], metrics["acc_emergencies"],
            np.dot(v, dt), np.dot(abs(jerk), dt)/seconds, np.dot(v-comfort, dt)/seconds]


def outcomes(root, plan):
    drives = []
    for folder in sorted({Path(r["branch"]).parent for r in plan["runs"]}):
        with np.load(folder/"pairs.npz") as data:
            rows, keep = [], []
            for i, t in enumerate(data["t"]):
                pair = [execution(root/f"{folder.name}-{i}-{j}", t, plan["seconds"]) for j in range(2)]
                if None in pair:
                    print(folder.name, "early arrival, excluding pair at", round(t, 2))
                    continue
                rows.append(pair)
                keep.append(i)
            if rows:
                drives.append((folder.name, {k: data[k][keep] for k in data}, np.array(rows)))
    return drives


def preferences(y):
    """Common prefix counts cancel. Prioritize contact, red crossings and emergency onsets, in order."""
    target = torch.as_tensor(y[:, :, -1]).softmax(1)[:, 0]
    for k in (2, 1, 0):
        diff = torch.as_tensor(y[:, 0, k]-y[:, 1, k])
        target = torch.where(diff != 0, (diff < 0).double(), target)
    return target


def fit(x, prior, target):
    delta = torch.zeros_like(prior, requires_grad=True)
    optimizer = torch.optim.LBFGS([delta], line_search_fn="strong_wolfe")

    def objective():
        optimizer.zero_grad()
        loss = F.binary_cross_entropy_with_logits(x @ (prior+delta), target, reduction="sum")
        loss = loss + .5*delta.square().sum()
        loss.backward()
        return loss

    optimizer.step(objective)
    return prior + delta.detach()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True, nargs="+")
    parser.add_argument("--out", type=Path, help="save a refit after leaving each drive out in turn")
    args = parser.parse_args()
    torch.set_num_threads(1)
    plans = [json.loads((root/"plan.json").read_text()) for root in args.data]
    plan = plans[0]
    if any(p["model"] != plan["model"] or p["seconds"] != plan["seconds"]
           or p.get("replan", False) != plan.get("replan", False) for p in plans):
        parser.error("pair collections need a common checkpoint, horizon and continuation policy")
    drives = [drive for root, p in zip(args.data, plans) for drive in outcomes(root, p)]
    x, y, drive = [], [], []
    ck = torch.load(plan["model"], weights_only=True, map_location="cpu")
    net = v2.Policy().eval()
    net.load_state_dict(ck["model"])
    seen = set()
    for name, data, observed in drives:
        keys = {(name, t) for t in data["t"]}
        if seen.intersection(keys):
            raise ValueError(f"overlapping sample times in {name}")
        seen.update(keys)
        d = {k: torch.as_tensor(data[k]).float() for k in v2_data.INPUTS}
        with torch.no_grad():
            features = net.motion_features(net.encode(d), torch.from_numpy(data["action"]), torch.from_numpy(data["paths"]))
            hidden = net.evaluate[:-1](features)
            x.append((hidden[:, 0]-hidden[:, 1]).double())
        y.append(observed)
        drive.extend([name]*len(observed))
        diff = observed[:, 0]-observed[:, 1]
        print(name, len(diff), "alternative wins", int((preferences(observed)<.5).sum()),
              "fewer / more emergencies", int((diff[:, 2]>0).sum()), int((diff[:, 2]<0).sum()),
              "mean distance / absolute jerk by choice", observed.mean(0)[:, 3:5].round(3).tolist())
    if not args.out:
        return
    if len(set(drive)) < 2:
        parser.error("need at least two drives for held-drive evaluation")
    x, y = torch.cat(x), np.concatenate(y)
    prior = net.evaluate[-1].weight[0].detach().double()
    target = preferences(y)
    output = torch.zeros_like(target)
    for name in sorted(set(drive)):
        test = torch.as_tensor(np.asarray(drive) == name)
        output[test] = x[test] @ fit(x[~test], prior, target[~test])
    for name, score in (("frozen", x @ prior), ("held drive", output)):
        print(name, "agreement", int(((score >= 0) == (target >= .5)).sum()), "/", len(score),
              "cross entropy", round(F.binary_cross_entropy_with_logits(score, target).item(), 4))
    fitted = fit(x, prior, target)
    with torch.no_grad():
        net.evaluate[-1].weight[0].copy_(fitted)
    ck.update(model=net.state_dict(), branch_drives=sorted(set(drive)), branch_seconds=plan["seconds"])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("xb") as f:
        torch.save(ck, f)


if __name__ == "__main__":
    main()
