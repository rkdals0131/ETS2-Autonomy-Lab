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
average displacement takes the regression loss, its index is the mode classification target);
"flow" is anchored flow matching: K anchors (k-means of the training futures, kmeans_anchors, a
buffer saved with the weights) and a velocity field v(x, t | scene, anchor) in the OUT_SCALE units.
Training (flow_loss): the anchor nearest the target in average displacement, x0 = that anchor plus
Gaussian noise (flow_noise), x1 = the target, x_t = (1 - t) x0 + t x1 with t ~ U(0, 1), loss
|v - (x1 - x0)|^2 over the valid points, plus the cross-entropy of the mode logits against that
anchor's index. Inference: flow_steps Euler steps from every anchor at once (no noise), so the K
candidates are a fixed graph for the ONNX export. All three return (traj [n, K, T, 4],
mode_logits [n, K]); K is 1 for "single" (logits 0).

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

HEADS = ("single", "multi", "flow")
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


class FlowField(nn.Module):
    """The flow head's velocity: (scene encoding [..., enc], x [..., F], anchor [..., F], t [..., 1])
    -> [..., F], all trajectories flattened in OUT_SCALE units (F = steps * 4)."""
    FREQS = 4

    def __init__(self, enc, flat, hidden):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(enc + 2 * flat + 1 + 2 * self.FREQS, hidden), nn.ReLU(),
                                 nn.Linear(hidden, hidden), nn.ReLU(), nn.Linear(hidden, flat))
        self.register_buffer("freqs", math.pi * 2.0 ** torch.arange(self.FREQS, dtype=torch.float32), persistent=False)
        nn.init.zeros_(self.net[-1].bias)
        nn.init.normal_(self.net[-1].weight, std=0.01)

    def forward(self, h, x, anchor, t):
        w = t * self.freqs
        return self.net(torch.cat([h, x, anchor, t, torch.sin(w), torch.cos(w)], dim=-1))


class TrajNet(nn.Module):
    def __init__(self, dim=64, layers=2, heads=4, ff=128, sub=64, hidden=128, head="single", modes=6, steps=16,
                 flow_steps=3, flow_noise=0.1):
        super().__init__()
        if head not in HEADS:
            raise ValueError(f"head must be one of {HEADS}")
        self.k = 1 if head == "single" else int(modes)
        self.steps = int(steps)
        self.arch = {"dim": dim, "layers": layers, "heads": heads, "ff": ff, "sub": sub, "hidden": hidden,
                     "head": head, "modes": self.k, "steps": self.steps}
        if head == "flow":
            self.arch.update(flow_steps=int(flow_steps), flow_noise=float(flow_noise))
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
        if head == "flow":
            self.head = None
            self.flow = FlowField(2 * dim, self.steps * 4, hidden)
            self.register_buffer("anchors", torch.zeros(self.k, self.steps, 4))
        else:
            self.flow = None
            self.head = nn.Sequential(nn.Linear(2 * dim, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU(),
                                      nn.Linear(hidden, self.k * self.steps * 4))
        self.mode_head = nn.Linear(2 * dim, self.k) if self.k > 1 else None
        self.register_buffer("scale", torch.tensor(OUT_SCALE), persistent=False)
        if self.head is not None:
            nn.init.zeros_(self.head[-1].bias)
            nn.init.normal_(self.head[-1].weight, std=0.01)

    def set_anchors(self, anchors):
        """anchors [K, T, 4] in the ego frame (m, rad, m/s)."""
        a = torch.as_tensor(np.asarray(anchors), dtype=torch.float32)
        if tuple(a.shape) != tuple(self.anchors.shape):
            raise ValueError(f"anchors {tuple(a.shape)}, the head wants {tuple(self.anchors.shape)}")
        self.anchors.copy_(a)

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
        if self.flow is not None:
            traj = self.sample(h)
        else:
            traj = self.head(h).reshape(-1, self.k, self.steps, 4) * self.scale
        logits = self.mode_head(h) if self.mode_head is not None else torch.zeros_like(h[:, :1])
        return traj, logits

    def sample(self, h):
        """The flow head's K candidates [n, K, T, 4]: flow_steps Euler steps from every anchor."""
        flat = self.steps * 4
        a = (self.anchors / self.scale).reshape(1, self.k, flat)
        x = a + torch.zeros_like(h[:, :1]).unsqueeze(-1)
        anchor = a.expand_as(x)
        hk = h.unsqueeze(1).expand(-1, self.k, -1)
        n_steps = self.arch["flow_steps"]
        dt = 1.0 / n_steps
        for i in range(n_steps):
            t = torch.full_like(x[..., :1], i * dt)
            x = x + dt * self.flow(hk, x, anchor, t)
        return x.reshape(-1, self.k, self.steps, 4) * self.scale


def build(size=None, head="single", modes=6, steps=16, **kwargs):
    """A TrajNet of a PRESETS size (or none) with kwargs over it; the flow head's anchors are
    zeros until set_anchors."""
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


def nearest_anchor(anchors, target, tmask):
    """Index [n] of the anchor [K, T, 4] nearest each target [n, T, 4] in average displacement over
    the valid points (tmask [n, T])."""
    denom = tmask.sum(1).clamp(min=1.0).unsqueeze(1)
    d = (anchors[None, :, :, :2] - target[:, None, :, :2]).norm(dim=-1)
    return ((d * tmask[:, None]).sum(-1) / denom).argmin(1)


def flow_loss(net, inputs, target, tmask, w_cls=1.0, weight=None, detail=False):
    """The flow head's loss (module docstring): flow matching from the nearest anchor plus noise to
    the target, and the mode cross-entropy (weight w_cls). Target yaw is taken the short way round
    from the anchor's. Samples without a valid point do not count; weight as loss_terms."""
    h = net.encode(*inputs)
    n = h.shape[0]
    k = nearest_anchor(net.anchors, target, tmask)
    a_phys = net.anchors[k]
    a = a_phys / net.scale
    x0 = a + net.arch["flow_noise"] * torch.randn_like(a)
    goal = torch.cat([target[..., :2], (a_phys[..., 2] + wrap_t(target[..., 2] - a_phys[..., 2])).unsqueeze(-1),
                      target[..., 3:4]], dim=-1) / net.scale
    m = tmask.unsqueeze(-1) > 0.5
    x1 = torch.where(m, goal, x0)
    t = torch.rand(n, 1, 1, device=h.device, dtype=h.dtype)
    xt = (1.0 - t) * x0 + t * x1
    v = net.flow(h, xt.flatten(1), a.flatten(1), t.reshape(n, 1)).reshape_as(a)
    denom = tmask.sum(1).clamp(min=1.0)
    fm = (((v - (x1 - x0)) ** 2).sum(-1) * tmask).sum(1) / denom
    cls = F.cross_entropy(net.mode_head(h), k, reduction="none")
    valid = (tmask.sum(1) > 0).float()
    if weight is not None:
        valid = valid * weight
    count = valid.sum().clamp(min=1e-6 if weight is not None else 1.0)
    loss = ((fm + w_cls * cls) * valid).sum() / count
    if not detail:
        return loss, None
    mean = lambda x: float((x.detach() * valid).sum() / count)
    return loss, {"flow": mean(fm), "cls": mean(cls)}


def training_loss(net, inputs, target, tmask, cfg, weight=None):
    """The training objective of the net's head: flow_loss for "flow", loss_terms on the forward
    pass for the others."""
    if net.arch["head"] == "flow":
        return flow_loss(net, inputs, target, tmask, cfg["w_cls"], weight=weight)
    traj, logits = net(*inputs)
    return loss_terms(traj, logits, target, tmask, cfg["w_yaw"], cfg["w_v"], cfg["w_cls"], weight=weight)


def kmeans_anchors(target, tmask, k, iters=50, seed=0, max_samples=200_000):
    """K anchors [K, T, 4] (float32, the ego frame's units): k-means (k-means++ start, Lloyd
    iterations) of the targets whose every point is valid, on the OUT_SCALE-scaled values. An
    empty cluster restarts at the sample farthest from its centre. At most max_samples targets
    (a seeded draw)."""
    tgt = np.asarray(target, dtype=np.float64)
    full = np.asarray(tmask).min(1) > 0.5
    x = (tgt[full] / np.asarray(OUT_SCALE)).reshape(int(full.sum()), -1)
    if len(x) < k:
        raise ValueError(f"{len(x)} complete targets for {k} anchors")
    rng = np.random.default_rng(seed)
    if len(x) > max_samples:
        x = x[rng.choice(len(x), max_samples, replace=False)]
    sq = (x * x).sum(1)

    def dist2(c):
        return np.maximum(sq[:, None] - 2.0 * x @ c.T + (c * c).sum(1)[None], 0.0)

    centres = [x[rng.integers(len(x))]]
    near = dist2(np.asarray(centres)).min(1)
    for _ in range(1, k):
        p = near / near.sum() if near.sum() > 0 else np.full(len(x), 1.0 / len(x))
        centres.append(x[rng.choice(len(x), p=p)])
        near = np.minimum(near, dist2(np.asarray(centres[-1:]))[:, 0])
    c = np.asarray(centres)
    for _ in range(iters):
        d = dist2(c)
        label = d.argmin(1)
        new = np.zeros_like(c)
        for j in range(k):
            members = label == j
            if members.any():
                new[j] = x[members].mean(0)
            else:
                far = int(d[np.arange(len(x)), label].argmax())
                new[j] = x[far]
                label[far] = j
        if np.allclose(new, c):
            c = new
            break
        c = new
    return (c.reshape(k, -1, 4) * np.asarray(OUT_SCALE)).astype(np.float32)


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
