"""Counterfactual traffic for offline action selection. Only the teacher opens future tracks.

Change the logged acceleration by the *difference* between the learned follower responses
under a proposal and the recorded truck pose. This preserves braking for unobserved causes
(e.g. an agent's red light). Other vehicles keep their recorded routes. No causal claim
is made for crossing traffic, lane choice or reactions outside the recorded distribution.
"""
from __future__ import annotations

import numpy as np
import torch

from . import response, scorer


def recorded_traffic(scene, grid, t):
    """From the present through t steps, including late arrivals and track ends."""
    tracks = scene["objects_future"]
    now = {str(int(o[8])): o[:4] for o in scene["objects"]}
    ids = list(tracks)
    n = len(ids)
    rows = np.zeros((n, t+1, 4))
    present = np.zeros((n, t+1), dtype=bool)
    sizes = np.array([scene["objects_future_info"][key][:2] for key in ids]).reshape(n, 2) / 2
    for i, key in enumerate(ids):
        if key in now:
            rows[i, 0] = now[key]
            present[i, 0] = True
        for dt, x, y, yaw, speed in tracks[key]:
            j = round(dt / grid.step)
            if 0 < j <= t:
                rows[i, j] = x, y, yaw, speed
                present[i, j] = True
    return rows, present, sizes


def load(path):
    state = torch.load(path, weights_only=True, map_location="cpu")
    model = response.Following() if "pressure.weight" in state else response.net(9)
    model.load_state_dict(state)
    return model.eval()


def leader_changes(centers, angles, half, speed, rows, sizes, valid):
    """Closest same-way leader of each recorded car with the truck at each proposal.
    Other car-to-car relations are shared across proposals (one-hop response)."""
    idx = np.flatnonzero(valid)
    gap, lead, _ = response.leader_match(rows[idx], sizes[idx], np.arange(len(idx)))
    p = rows[idx]
    c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
    dx = centers[:, :, None, 0] - p[None, None, :, 0]
    dy = centers[:, :, None, 1] - p[None, None, :, 1]
    forward, lateral = c * dx + s * dy, c * dy - s * dx
    ang = angles[:, :, None] - p[None, None, :, 2]
    aligned, across = np.cos(ang), np.abs(np.sin(ang))
    l, w = half[:, 0, None], half[:, 1, None]
    hit = (aligned > np.sqrt(.5)) & (forward > 0) & (np.abs(lateral) < sizes[idx, 1] + w * aligned + l * across)
    gaps = np.where(hit, forward - sizes[idx, 0] - l * aligned - w * across, np.inf)
    nearest = gaps.min(1)
    projected = np.take_along_axis(aligned, gaps.argmin(1)[:, None], 1)[:, 0] * speed[:, None]
    return idx, np.minimum(nearest, gap), np.where(nearest < gap, projected, lead), nearest < gap


@torch.inference_mode()
def traffic(sample, paths, grid, arrays, model):
    n, steps = paths.shape[:2]
    rows, present, sizes = recorded_traffic(sample, grid, steps)
    centers = rows[:, 1:, :2]
    replay = dict(obj_c=centers, obj_yaw=rows[:, 1:, 2], obj_half=sizes,
                  lights=scorer.lights_of(arrays), present=present[:, 1:])
    delta_a = np.zeros((n, len(rows), steps))
    if len(rows) == 0 or steps < 2:
        return replay, replay, np.zeros(n), np.zeros(n)
    mobile = np.isin([sample["objects_future_info"][k][2] for k in sample["objects_future"]], (0, 1))
    # The factual trajectory enters this paired subtraction only. It is never
    # a candidate, a positive training label or an input to the deployed policy.
    future = np.array(sample["future"], float)
    time = grid.times[:steps]
    reference = np.stack([np.interp(time, future[:, 0], col) for col in future[:, 1:5].T], -1)
    all_paths = np.concatenate([reference[None], paths])
    boxes, yaw, half = scorer.ego_boxes(all_paths, time, arrays)
    for j in range(1, steps):
        valid = present[:, j]
        if not valid.any():
            continue
        idx, gap, speed, follows = leader_changes(boxes[:, j-1], yaw[:, j-1], half, all_paths[:, j-1, 3],
                                                   rows[:, j], sizes, valid)
        active = np.flatnonzero(follows.any(0) & mobile[idx] & present[idx, j-1] & present[idx, j+1])
        if not active.size:
            continue
        ids = idx[active]
        v = rows[ids, j, 3]
        a = (v - rows[ids, j-1, 3]) / grid.step
        obs = [np.broadcast_to(z, (n + 1, len(ids))) for z in (v, a, a, 2 * sizes[ids, 0])]
        x = response.features(*obs, gap[:, active], speed[:, active])
        # The second head estimates the mean reaction over the next two seconds.
        pred = model(torch.as_tensor(x, dtype=torch.float32))[..., 1].numpy()
        delta_a[:, ids, j] = pred[1:] - pred[:1]

    # A first-order perturbation along the recorded tangent. A braking follower
    # cannot move backward, and a discontinuity in its track ends the response.
    delta_v = np.zeros((n, len(rows)))
    offset = np.zeros_like(delta_v)
    adjusted = np.broadcast_to(centers, (n, *centers.shape)).copy()
    for j in range(steps):
        continuous = present[:, j] & present[:, j+1]
        dv = np.maximum(-rows[:, j+1, 3], delta_v + grid.step * delta_a[:, :, j])
        offset = np.where(continuous, offset + grid.step * (dv + delta_v) / 2, 0.)
        delta_v = np.where(continuous, dv, 0.)
        psi = rows[:, j+1, 2]
        adjusted[:, :, j] += offset[:, :, None] * np.stack([np.cos(psi), np.sin(psi)], -1)
    lost = np.maximum(0., -offset).sum(1)
    brake = np.maximum(0., -delta_a).max(axis=(1, 2))
    return replay, dict(replay, obj_c=adjusted), lost, brake
