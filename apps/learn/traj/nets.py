"""The trajectory networks of stage B (docs/40) and the two simple baselines.

TrajNet: a vector scene encoder (a small VectorNet / Wayformer):
- each map polyline chunk (scene.py: route, lane centrelines) and each object track (now and its
  past) through a polyline subgraph: a point MLP, max-pool over the polyline's valid points,
  that pooled vector joined to every point, a second MLP and a second max-pool (VectorNet's
  subgraph, two layers);
- lights, junctions, conflicts, the stop in force, the goal and the ego vector through small MLPs;
- a learned type embedding per token kind added, then global self-attention over all the tokens
  (model._Block of stage A: pre-norm, written out for the ONNX export) with a key padding mask
  (the ego token is never masked, so no row is fully masked);
- the ego token's output and a max-pool over all valid tokens feed the trajectory head.
Heads: "single" regresses one trajectory [T, 4] (x, y, yaw, v in the ego frame); "multi" gives
K trajectories and K mode logits, trained winner-takes-all (the mode nearest the target in
average displacement takes the regression loss, its index is the mode classification target).
Both return (traj [n, K, T, 4], mode_logits [n, K]); K is 1 for "single" (logits 0).

Sizes: PRESETS for about 100k, 300k and 1M parameters with the single head and 16 output points
(the multi head adds (K - 1) * 64 * hidden parameters). Baselines (numpy): cv_straight (straight
ahead at the speed now) and route_cv (along the route line at the speed now).
"""
import math

import numpy as np
import torch
import torch.nn.functional as F
from torch import nn

import model as M

from . import scene as S

HEADS = ("single", "multi")
SIZES = ("100k", "300k", "1m")
SIZE_TARGETS = {"100k": 100_000, "300k": 300_000, "1m": 1_000_000}
# TrajNet arguments per size; parameter counts (single head, 16 points) in the comments (test_traj
# checks they stay within 10 % of the target).
PRESETS = {
    "100k": dict(dim=52, layers=2, heads=4, ff=104, sub=32, hidden=96),        # 99,200
    "300k": dict(dim=80, layers=3, heads=4, ff=160, sub=64, hidden=176),       # 296,208
    "1m": dict(dim=140, layers=4, heads=4, ff=280, sub=96, hidden=256),        # 976,264
}
OUT_SCALE = (20.0, 10.0, 0.5, 10.0)     # x m, y m, yaw rad, v m/s per unit of the head's output
TOKEN_TYPES = ("route", "lane", "object", "light", "junction", "conflict", "stop", "goal", "ego")
BIG = 1e9


def masked_max(h, mask, dim):
    """Max of h [..., L, H] over dim where mask [..., L] > 0.5; zeros where nothing counts."""
    keep = (mask > 0.5).unsqueeze(-1)
    pooled = torch.where(keep, h, torch.full_like(h, -BIG)).amax(dim)
    some = (mask.amax(dim) > 0.5).unsqueeze(-1)
    return torch.where(some, pooled, torch.zeros_like(pooled))


class Subgraph(nn.Module):
    """Two-layer polyline subgraph (VectorNet): x [n, P, L, F], mask [n, P, L] -> [n, P, out]."""

    def __init__(self, inputs, hidden, out):
        super().__init__()
        self.l1 = nn.Sequential(nn.Linear(inputs, hidden), nn.LayerNorm(hidden), nn.ReLU())
        self.l2 = nn.Sequential(nn.Linear(2 * hidden, out), nn.LayerNorm(out), nn.ReLU())

    def forward(self, x, mask):
        h = self.l1(x)
        pooled = masked_max(h, mask, 2)
        h = torch.cat([h, pooled.unsqueeze(2).expand_as(h)], dim=-1)
        return masked_max(self.l2(h), mask, 2)


def _embed(inputs, dim):
    return nn.Sequential(nn.Linear(inputs, dim), nn.ReLU(), nn.Linear(dim, dim))


class TrajNet(nn.Module):
    def __init__(self, dim=64, layers=2, heads=4, ff=128, sub=64, hidden=128, head="single", modes=6, steps=16):
        super().__init__()
        if head not in HEADS:
            raise ValueError(f"head must be one of {HEADS}")
        self.k = 1 if head == "single" else int(modes)
        self.steps = int(steps)
        self.arch = {"dim": dim, "layers": layers, "heads": heads, "ff": ff, "sub": sub, "hidden": hidden,
                     "head": head, "modes": self.k, "steps": self.steps}
        self.map_sub = Subgraph(S.MAP_PT + S.MAP_ATTR, sub, dim)
        self.obj_sub = Subgraph(S.OBJ_PT + S.OBJ_ATTR, sub, dim)
        self.obj_attr = nn.Linear(S.OBJ_ATTR, dim)
        self.light = _embed(S.LIGHT_F, dim)
        self.junction = _embed(S.JUNCTION_F, dim)
        self.conflict = _embed(S.CONFLICT_F, dim)
        self.stop = _embed(S.STOP_F, dim)
        self.goal = _embed(S.GOAL_F, dim)
        self.ego = _embed(S.EGO_F, dim)
        self.types = nn.Parameter(torch.randn(len(TOKEN_TYPES), dim) * 0.02)
        self.blocks = nn.ModuleList([M._Block(dim, heads, ff) for _ in range(layers)])
        self.norm = nn.LayerNorm(dim)
        self.head = nn.Sequential(nn.Linear(2 * dim, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU(),
                                  nn.Linear(hidden, self.k * self.steps * 4))
        self.mode_head = nn.Linear(2 * dim, self.k) if self.k > 1 else None
        self.register_buffer("scale", torch.tensor(OUT_SCALE), persistent=False)
        nn.init.zeros_(self.head[-1].bias)
        nn.init.normal_(self.head[-1].weight, std=0.01)

    def encode(self, map_pts, map_attr, map_mask, obj_pts, obj_attr, obj_mask, light, light_mask, junction,
               junction_mask, conflict, conflict_mask, stop, goal, goal_mask, ego):
        """[n, 2 * dim]: the ego token's output and the max over all valid tokens."""
        t = self.types
        pts = map_pts.shape[2]
        m_in = torch.cat([map_pts, map_attr.unsqueeze(2).expand(-1, -1, pts, -1)], dim=-1)
        map_tok = self.map_sub(m_in, map_mask) + map_attr[..., 0:1] * t[0] + map_attr[..., 1:2] * t[1]
        track = obj_pts.shape[2]
        o_in = torch.cat([obj_pts, obj_attr.unsqueeze(2).expand(-1, -1, track, -1)], dim=-1)
        obj_tok = self.obj_sub(o_in, obj_mask) + self.obj_attr(obj_attr) + t[2]
        ego_tok = self.ego(ego).unsqueeze(1) + t[8]
        tokens = torch.cat([ego_tok, map_tok, obj_tok, self.light(light) + t[3], self.junction(junction) + t[4],
                            self.conflict(conflict) + t[5], self.stop(stop).unsqueeze(1) + t[6],
                            self.goal(goal).unsqueeze(1) + t[7]], dim=1)
        one = torch.ones_like(goal_mask).unsqueeze(1)
        keep = torch.cat([one, map_mask.amax(2), obj_mask[:, :, 0], light_mask, junction_mask, conflict_mask, one,
                          goal_mask.unsqueeze(1)], dim=1)
        bias = ((1.0 - keep) * -BIG)[:, None, None, :]
        for block in self.blocks:
            tokens = block(tokens, bias)
        tokens = self.norm(tokens)
        return torch.cat([tokens[:, 0], masked_max(tokens, keep, 1)], dim=-1)

    def forward(self, *inputs):
        """inputs in scene.INPUT_NAMES order -> (traj [n, K, T, 4], mode_logits [n, K])."""
        h = self.encode(*inputs)
        traj = self.head(h).reshape(-1, self.k, self.steps, 4) * self.scale
        logits = self.mode_head(h) if self.mode_head is not None else torch.zeros_like(h[:, :1])
        return traj, logits


def build(size=None, head="single", modes=6, steps=16, **kwargs):
    args = dict(PRESETS[size]) if size else {}
    args.update(kwargs)
    net = TrajNet(head=head, modes=modes, steps=steps, **args)
    net.arch["size"] = size
    return net


def from_arch(arch):
    """The network a checkpoint's arch describes (TrajNet.arch plus "size")."""
    net = TrajNet(**{k: v for k, v in arch.items() if k != "size"})
    net.arch["size"] = arch.get("size")
    return net


def parameter_count(net):
    return sum(p.numel() for p in net.parameters())


def wrap_t(a):
    return torch.atan2(torch.sin(a), torch.cos(a))


def loss_terms(traj, logits, target, tmask, w_yaw=5.0, w_v=1.0, w_cls=1.0, detail=False, weight=None):
    """The imitation loss: smooth L1 on position (x, y, m, beta 1), yaw (wrapped, rad, beta 0.1,
    weight w_yaw) and speed (m/s, beta 1, weight w_v), averaged over the valid target points of a
    sample; with K > 1 modes only the winner (smallest average displacement) is regressed and its
    index is the cross-entropy target of the mode logits (weight w_cls). Samples without a valid
    point do not count. weight [n]: per-sample weights of the mean (None: all 1). Returns (loss,
    dict of the mean terms when detail, else None: reading them waits for the GPU)."""
    m = tmask.unsqueeze(1)
    denom = tmask.sum(1).clamp(min=1.0).unsqueeze(1)
    dpos = traj[..., :2] - target[:, None, :, :2]
    zero = torch.zeros_like(dpos)
    pos = F.smooth_l1_loss(dpos, zero, reduction="none", beta=1.0).sum(-1)
    dyaw = wrap_t(traj[..., 2] - target[:, None, :, 2])
    yaw = F.smooth_l1_loss(dyaw, torch.zeros_like(dyaw), reduction="none", beta=0.1)
    dv = traj[..., 3] - target[:, None, :, 3]
    vel = F.smooth_l1_loss(dv, torch.zeros_like(dv), reduction="none", beta=1.0)
    per = ((pos + w_yaw * yaw + w_v * vel) * m).sum(-1) / denom            # [n, K]
    valid = (tmask.sum(1) > 0).float()
    if weight is not None:
        valid = valid * weight
    count = valid.sum().clamp(min=1e-6 if weight is not None else 1.0)
    if traj.shape[1] == 1:
        win = torch.zeros(traj.shape[0], dtype=torch.long, device=traj.device)
        cls = torch.zeros_like(valid)
    else:
        ade = (dpos.norm(dim=-1) * m).sum(-1) / denom
        win = ade.detach().argmin(1)
        cls = F.cross_entropy(logits, win, reduction="none")
    pick = lambda x: x.gather(1, win[:, None]).squeeze(1)
    reg = pick(per)
    loss = ((reg + w_cls * cls) * valid).sum() / count
    if not detail:
        return loss, None
    mean = lambda x: float((x.detach() * valid).sum() / count)
    terms = {"pos": mean(pick((pos * m).sum(-1) / denom)), "yaw": mean(pick((yaw * m).sum(-1) / denom)),
             "v": mean(pick((vel * m).sum(-1) / denom)), "cls": mean(cls)}
    return loss, terms


# ---- Baselines --------------------------------------------------------------------------------
def cv_straight(ego_v, times):
    """[N, T, 4]: straight ahead at the speed now."""
    v = np.asarray(ego_v, dtype=np.float64)[:, None]
    t = np.asarray(times)[None]
    out = np.zeros((len(v), len(times), 4))
    out[..., 0] = v * t
    out[..., 3] = v
    return out


def along(route, s):
    """Points [len(s), 2] and headings at arc lengths s on a polyline (extrapolated past both ends
    along the end segments)."""
    r = np.asarray(route, dtype=np.float64)
    seg = np.linalg.norm(np.diff(r, axis=0), axis=1)
    keep = np.concatenate([[True], seg > 1e-9])
    r = r[keep]
    seg = np.linalg.norm(np.diff(r, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    k = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(seg) - 1)
    u = (s - cum[k]) / seg[k]
    d = r[k + 1] - r[k]
    return r[k] + u[:, None] * d, np.arctan2(d[:, 1], d[:, 0])


def route_cv(ego_v, route, route_n, times):
    """[N, T, 4]: along the route line from base_link's projection at the speed now (straight
    ahead when a sample has fewer than two route points)."""
    out = cv_straight(ego_v, times)
    t = np.asarray(times)
    for i in range(len(out)):
        n = int(route_n[i])
        if n < 2:
            continue
        r = np.asarray(route[i][:n], dtype=np.float64)
        seg = np.linalg.norm(np.diff(r, axis=0), axis=1)
        if seg.sum() < 1e-6:
            continue
        s0, _, _ = S.route_project(np.zeros((1, 2)), r)
        xy, head = along(r, s0[0] + float(ego_v[i]) * t)
        out[i, :, :2] = xy
        out[i, :, 2] = S.wrap(head)
    return out


BASELINES = {"cv_straight": lambda a, g: cv_straight(a["ego_v"], g.times),
             "route_cv": lambda a, g: route_cv(a["ego_v"], a["route"], a["route_n"], g.times)}
