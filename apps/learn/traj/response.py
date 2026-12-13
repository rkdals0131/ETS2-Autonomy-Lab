"""Estimate the response to a leader from the other vehicles in C7 game recordings.

An observation is one vehicle at a particular time, not a driver demonstration.
Only its own subsequent speed is a target. Train and validate on separate journeys.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
import torch
from torch import nn

from . import scene, scorer


def idm(speed, gap, leader, target=30.0):
    desired = 2.0 + np.maximum(0.0, 2.0 * speed + speed * (speed - leader) / (2.0 * math.sqrt(8.0)))
    return np.clip(2.0 * (1.0 - (speed / target) ** 4 - (desired / np.maximum(gap, 0.1)) ** 2), -9.0, 2.0)


def leader_match(rows, half, followers):
    """Closest aligned forward vehicle, its projected speed and its row index."""
    yaw = rows[followers, 2, None]
    dx = rows[None, :, 0] - rows[followers, 0, None]
    dy = rows[None, :, 1] - rows[followers, 1, None]
    c, s = np.cos(yaw), np.sin(yaw)
    forward = dx * c + dy * s
    lateral = dy * c - dx * s
    angle = rows[None, :, 2] - yaw
    aligned, across = np.cos(angle), np.abs(np.sin(angle))
    reach = half[:, 0] * np.abs(aligned) + half[:, 1] * across
    width = half[:, 0] * across + half[:, 1] * np.abs(aligned)
    matches = (aligned > math.sqrt(0.5)) & (forward > 0) & (np.abs(lateral) < half[followers, 1, None] + width)
    gaps = np.where(matches, forward - half[followers, 0, None] - reach, np.inf)
    lead = gaps.argmin(axis=1)
    gap = gaps[np.arange(len(followers)), lead]
    return gap, np.where(np.isfinite(gap), aligned[np.arange(len(followers)), lead] * rows[lead, 3], 0.0), np.where(np.isfinite(gap), lead, -1)


def sample_tick(raw):
    """Return the original 0.5 s C7 grid index despite traffic arrival jitter."""
    return round(raw["stamp_s"] * 2)


def features(v, a, history, length, gap, leader):
    # Speeds in m/s, differences in m/s, and time headway. A missing lead
    # contributes no closing speed or interaction term.
    valid = np.isfinite(gap)
    delta = np.where(valid, leader - v, 0.)
    inv = np.where(valid, 1 / (1 + np.maximum(gap, 0)), 0.)
    longitudinal = np.stack([v / scene.SPEED, a / scene.ACC, history / scene.ACC,
                             length / 10], axis=-1)
    interaction = np.stack([valid, np.log1p(inv * scene.DIST), delta / scene.SPEED,
                            np.log1p(v * inv), -delta * inv], axis=-1)
    return np.concatenate([longitudinal, interaction], -1)


def observations(raw):
    """Current followers and their lead. Keep the same box association in IDM replay."""
    objects = np.array(raw["objects"], dtype=float)
    if not len(objects):
        return
    v = raw["ego"]["v"]
    if v is None or v < 0:
        return
    f = np.flatnonzero(np.isin(objects[:, 7], (0, 1)))
    if not len(f):
        return
    # Current articulations and full lengths include the rear trailer on the B-double.
    arrays = scorer.scoring_inputs(raw, scene.Grid())
    centers, yaw, half = scorer.ego_boxes(np.zeros((1, 1, 4)), np.zeros(1), arrays)
    truck = np.column_stack([centers[0, 0], yaw[0, 0], np.full(len(half), v)])
    sizes = np.where(objects[:, 4:6] > 0, objects[:, 4:6], scorer.OBJ_DEFAULT_M)
    gap, lead, index = leader_match(np.vstack([objects[:, :4], truck]),
                                          np.vstack([sizes / 2, half]), f)
    return objects[f], sizes[f, 0], gap, lead, index >= len(objects)


def past_acceleration(raw, row):
    history = raw["objects_past"].get(str(int(row[8])), [])
    previous = next((x[-1] for x in history if round(x[0], 2) == -.5), row[3])
    return 2 * (row[3] - previous)


def samples(raw):
    state = observations(raw)
    if state is None:
        return
    followers, length, gap, lead, behind_ego = state
    labels = []
    for i, row in enumerate(followers):
        key = str(int(row[8]))
        future = {round(t, 2): x[-1] for t, *x in raw["objects_future"].get(key, [])}
        if .5 not in future or 2. not in future:
            continue
        past = past_acceleration(raw, row)
        labels.append([row[3], row[6], past, length[i], gap[i], lead[i],
                       behind_ego[i], future[.5], future[2.]])
    if labels:
        return np.array(labels)


def read(path):
    with path.open(encoding="utf8") as stream:
        return np.concatenate([x for line in stream if (x := samples(json.loads(line))) is not None])


def net(width):
    return nn.Sequential(nn.Linear(width, 32), nn.SiLU(), nn.Linear(32, 32), nn.SiLU(), nn.Linear(32, 2))


class Following(nn.Module):
    """Free acceleration minus a learned following penalty.

    Holding the follower and its history fixed, a smaller gap or a slower
    leader cannot increase acceleration. With no leader the penalty is zero.
    """
    def __init__(self):
        super().__init__()
        self.free = net(4)
        self.state = nn.Linear(4, 32)
        self.pressure = nn.Linear(4, 32, bias=False)
        self.penalty = nn.Linear(32, 2, bias=False)

    def forward(self, x):
        own = x[..., :4]
        near, closing, headway, rate = x[..., 5:].unbind(-1)
        influence = torch.stack([near, -closing, headway, rate.relu()], -1)
        hidden = self.state(own) + nn.functional.linear(influence, self.pressure.weight.abs())
        penalty = nn.functional.linear(hidden.sigmoid(), self.penalty.weight.abs())
        return self.free(own) - near.unsqueeze(-1) * penalty


def fit(x, y, epochs, seed, constrained=False):
    torch.manual_seed(seed)
    model = Following() if constrained else net(x.shape[1])
    opt = torch.optim.AdamW(model.parameters(), lr=.003)
    for _ in range(epochs):
        for idx in torch.randperm(len(x)).split(1024):
            loss = nn.functional.smooth_l1_loss(model(x[idx]), y[idx])
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
    return model.eval()


def tensors(table):
    v, a, prev, length, gap, speed = table[:, :6].T
    x = features(v, a, prev, length, gap, speed)
    # Average acceleration targets avoid favoring a long horizon by its magnitude.
    y = (table[:, 7:] - v[:, None]) / np.array([.5, 2.])
    return torch.as_tensor(x, dtype=torch.float32), torch.as_tensor(y, dtype=torch.float32)


@torch.no_grad()
def measure(table, own, following):
    v, a, _, _, gap, speed, ego = table[:, :7].T
    x, _ = tensors(table)
    predictions = dict(coast=np.zeros_like(v[:, None]), last=a[:, None], idm=idm(v, gap, speed)[:, None],
                       own=own(x[:, :4]).numpy(), interaction=following(x).numpy())
    masks = dict(moving=v > 1., truck_leads=ego > 0, approaching=(ego > 0) & (v > speed),
                 decelerating=(ego > 0) & (table[:, -1] < v))
    result = {}
    for key, idx in masks.items():
        if not idx.any():
            continue
        mae = {}
        for name, acc in predictions.items():
            pred = np.maximum(0., v[:, None] + acc * np.array([.5, 2.]))
            mae[name] = np.round(abs(pred[idx] - table[idx, 7:]).mean(0), 4).tolist()
        result[key] = dict(n=int(idx.sum()), mae_mps=mae)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--train", type=Path, nargs="+", required=True)
    ap.add_argument("--val", type=Path, nargs="+", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--constrained", action="store_true", help="monotone gap and leader-speed response")
    ap.add_argument("--reuse-observations", type=Path, help="read previously extracted observations by journey ID")
    args = ap.parse_args()
    torch.set_num_threads(1)
    args.out.mkdir(parents=True, exist_ok=True)

    def load(path):
        name = path.parent.name + ".npy"
        if args.reuse_observations:
            values = np.load(args.reuse_observations / name)
        else:
            values = read(path)
            np.save(args.out / name, values)
        # A missing GT acceleration still has a finite backward speed difference.
        missing = ~np.isfinite(values[:, 1])
        values[missing, 1] = values[missing, 2]
        return values

    train = np.concatenate([load(p) for p in args.train])
    x, y = tensors(train)
    own = fit(x[:, :4], y, args.epochs, 0)
    following = fit(x, y, args.epochs, 0, args.constrained)
    torch.save(following.state_dict(), args.out / "interaction.pt")
    torch.save(own.state_dict(), args.out / "own.pt")
    print("training observations", len(x), flush=True)
    for path in args.val:
        print(path.parent.name, json.dumps(measure(load(path), own, following)), flush=True)


if __name__ == "__main__":
    main()
