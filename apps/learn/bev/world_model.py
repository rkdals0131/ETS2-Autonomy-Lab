"""Hybrid Semantic BEV World Model & Query-Based Trajectory Planner."""
import math
import torch
import torch.nn as nn
import torch.nn.functional as F

from bev import grid as G


class ConvBlock(nn.Module):
    def __init__(self, c_in, c_out, stride=1):
        super().__init__()
        self.conv = nn.Conv2d(c_in, c_out, 3, stride=stride, padding=1, bias=False)
        self.norm = nn.GroupNorm(min(8, c_out), c_out)
        self.act = nn.GELU()

    def forward(self, x):
        return self.act(self.norm(self.conv(x)))


class ResBlock(nn.Module):
    def __init__(self, channels):
        super().__init__()
        self.c1 = ConvBlock(channels, channels)
        self.c2 = nn.Conv2d(channels, channels, 3, padding=1, bias=False)
        self.n2 = nn.GroupNorm(min(8, channels), channels)
        self.act = nn.GELU()

    def forward(self, x):
        return self.act(x + self.n2(self.c2(self.c1(x))))


class BevStem(nn.Module):
    """Downsamples [B, C_in, 320, 160] to spatial BEV latent [B, D, 40, 20] and skip [B, D//2, 80, 40]."""

    def __init__(self, c_in, d_model=128):
        super().__init__()
        c_mid = d_model // 2
        self.s1 = nn.Sequential(ConvBlock(c_in, 32, stride=2), ConvBlock(32, c_mid, stride=2), ResBlock(c_mid))
        self.s2 = nn.Sequential(ConvBlock(c_mid, d_model, stride=2), ResBlock(d_model))

    def forward(self, x):
        skip = self.s1(x)
        latent = self.s2(skip)
        return latent, skip


class BevStemA(BevStem):
    """Privileged GT semantic BEV encoder (28 channels)."""

    def __init__(self, d_model=128):
        super().__init__(len(G.CHANNELS), d_model)


class PillarStemB(BevStem):
    """LiDAR / depth height-band pillar encoder distilled against BevStemA in BEV latent space."""

    def __init__(self, c_lidar=12, d_model=128):
        super().__init__(c_lidar, d_model)


class SceneTokenEncoder(nn.Module):
    """Encodes sparse agent states (blinkers, priority, path intent) and ego/route context into [B, N, D]."""

    def __init__(self, ego_dim=16, agent_dim=14, d_model=128):
        super().__init__()
        self.ego_proj = nn.Sequential(nn.Linear(ego_dim, d_model), nn.GELU(), nn.Linear(d_model, d_model))
        self.agent_proj = nn.Sequential(nn.Linear(agent_dim, d_model), nn.GELU(), nn.Linear(d_model, d_model))
        self.ego_type = nn.Parameter(torch.zeros(1, 1, d_model))
        self.agent_type = nn.Parameter(torch.zeros(1, 1, d_model))

    def forward(self, ego_vec, agent_feats=None, agent_mask=None):
        ego_tok = self.ego_proj(ego_vec).unsqueeze(1) + self.ego_type
        ego_mask = torch.ones((ego_vec.shape[0], 1), dtype=torch.bool, device=ego_vec.device)
        if agent_feats is None or agent_feats.shape[1] == 0:
            return ego_tok, ego_mask
        a_tok = self.agent_proj(agent_feats) + self.agent_type
        if agent_mask is None:
            agent_mask = torch.ones(agent_feats.shape[:2], dtype=torch.bool, device=ego_vec.device)
        return torch.cat([ego_tok, a_tok], dim=1), torch.cat([ego_mask, agent_mask.bool()], dim=1)


class OccupancyWorldHead(nn.Module):
    """Decodes 12-step (0.5..6.0 s) future occupancy logits [B, 12, 2, H, W] and velocity [B, 12, 2, H, W]."""

    def __init__(self, d_model=128, steps=G.FUTURE_STEPS):
        super().__init__()
        self.steps = steps
        c_mid = d_model // 2
        self.up1 = ConvBlock(d_model + c_mid, c_mid)
        self.up2 = ConvBlock(c_mid, 48)
        self.occ_out = nn.Conv2d(48, steps * 2, 1)
        self.vel_out = nn.Conv2d(48, steps * 2, 1)

    def forward(self, latent, skip):
        h = F.interpolate(latent, size=skip.shape[-2:], mode="bilinear", align_corners=False)
        h = self.up1(torch.cat([h, skip], dim=1))
        h = F.interpolate(h, size=(G.ROWS // 2, G.COLS // 2), mode="bilinear", align_corners=False)
        h = self.up2(h)
        h = F.interpolate(h, size=(G.ROWS, G.COLS), mode="bilinear", align_corners=False)
        occ_logits = self.occ_out(h).view(h.shape[0], self.steps, 2, G.ROWS, G.COLS)
        vel = self.vel_out(h).view(h.shape[0], self.steps, 2, G.ROWS, G.COLS)
        return occ_logits, vel


def _sin_cos_2d(h, w, d_model, device):
    assert d_model % 4 == 0
    quarter = d_model // 4
    omega = torch.exp(torch.arange(quarter, device=device, dtype=torch.float32) * (-math.log(10000.0) / quarter))
    ys = torch.linspace(-1.0, 1.0, h, device=device)
    xs = torch.linspace(-1.0, 1.0, w, device=device)
    gy, gx = torch.meshgrid(ys, xs, indexing="ij")
    ey = gy.reshape(-1, 1) * omega.unsqueeze(0)
    ex = gx.reshape(-1, 1) * omega.unsqueeze(0)
    return torch.cat([ey.sin(), ey.cos(), ex.sin(), ex.cos()], dim=-1).unsqueeze(0)


class CrossAttnLayer(nn.Module):
    """Explicit MatMul/Softmax cross-attention + FFN for deterministic ONNX export."""

    def __init__(self, d_model, heads=4):
        super().__init__()
        assert d_model % heads == 0
        self.heads = heads
        self.d_head = d_model // heads
        self.n_q = nn.LayerNorm(d_model)
        self.n_kv = nn.LayerNorm(d_model)
        self.wq = nn.Linear(d_model, d_model)
        self.wk = nn.Linear(d_model, d_model)
        self.wv = nn.Linear(d_model, d_model)
        self.wo = nn.Linear(d_model, d_model)
        self.n_ff = nn.LayerNorm(d_model)
        self.ff = nn.Sequential(nn.Linear(d_model, d_model * 2), nn.GELU(), nn.Linear(d_model * 2, d_model))

    def forward(self, q, kv, kv_mask=None):
        b, nq, d = q.shape
        nk = kv.shape[1]
        qh = self.wq(self.n_q(q)).view(b, nq, self.heads, self.d_head).transpose(1, 2)
        kvn = self.n_kv(kv)
        kh = self.wk(kvn).view(b, nk, self.heads, self.d_head).transpose(1, 2)
        vh = self.wv(kvn).view(b, nk, self.heads, self.d_head).transpose(1, 2)
        scores = torch.matmul(qh, kh.transpose(-2, -1)) * (self.d_head ** -0.5)
        if kv_mask is not None:
            scores = scores + (~kv_mask[:, None, None, :]).to(scores.dtype) * (-1e9)
        attn = torch.softmax(scores, dim=-1)
        out = torch.matmul(attn, vh).transpose(1, 2).contiguous().view(b, nq, d)
        x = q + self.wo(out)
        return x + self.ff(self.n_ff(x))


class QueryTrajectoryHead(nn.Module):
    """K-mode intention query decoder cross-attending over BEV latent and sparse scene tokens."""

    def __init__(self, d_model=128, modes=6, horizon=12, heads=4, layers=2):
        super().__init__()
        self.modes = modes
        self.horizon = horizon
        self.queries = nn.Parameter(torch.randn(1, modes, d_model) * 0.02)
        self.pool = nn.AvgPool2d(kernel_size=2, stride=2)
        self.layers = nn.ModuleList([CrossAttnLayer(d_model, heads=heads) for _ in range(layers)])
        self.norm = nn.LayerNorm(d_model)
        self.traj_proj = nn.Linear(d_model, horizon * 4)
        self.score_proj = nn.Linear(d_model, 1)

    def forward(self, bev_latent, scene_tokens=None, scene_mask=None):
        pooled = self.pool(bev_latent)
        b, d, h, w = pooled.shape
        bev_tok = pooled.flatten(2).transpose(1, 2) + _sin_cos_2d(h, w, d, pooled.device)
        bev_mask = torch.ones((b, h * w), dtype=torch.bool, device=pooled.device)
        if scene_tokens is not None:
            kv = torch.cat([bev_tok, scene_tokens], dim=1)
            kv_mask = torch.cat([bev_mask, scene_mask], dim=1) if scene_mask is not None else None
        else:
            kv, kv_mask = bev_tok, None
        q = self.queries.expand(b, -1, -1)
        for layer in self.layers:
            q = layer(q, kv, kv_mask)
        q = self.norm(q)
        trajs = self.traj_proj(q).view(b, self.modes, self.horizon, 4)
        logits = self.score_proj(q).squeeze(-1)
        return trajs, logits


class HybridBevWorldPlanner(nn.Module):
    """Shared BEV latent + sparse agent tokens feeding auxiliary world-model and query trajectory heads."""

    def __init__(self, d_model=128, modes=6, horizon=12, c_lidar=12, ego_dim=16, agent_dim=14):
        super().__init__()
        self.encoder_a = BevStemA(d_model=d_model)
        self.encoder_b = PillarStemB(c_lidar=c_lidar, d_model=d_model)
        self.tokens = SceneTokenEncoder(ego_dim=ego_dim, agent_dim=agent_dim, d_model=d_model)
        self.world_head = OccupancyWorldHead(d_model=d_model)
        self.plan_head = QueryTrajectoryHead(d_model=d_model, modes=modes, horizon=horizon)

    def forward(self, grid, ego_vec, agent_feats=None, agent_mask=None, encoder="a", decode_world=True):
        latent, skip = self.encoder_a(grid) if encoder == "a" else self.encoder_b(grid)
        scene_tok, scene_mask = self.tokens(ego_vec, agent_feats, agent_mask)
        trajs, mode_logits = self.plan_head(latent, scene_tok, scene_mask)
        out = {"latent": latent, "trajs": trajs, "mode_logits": mode_logits}
        if decode_world:
            occ_logits, vel = self.world_head(latent, skip)
            out["occ_logits"] = occ_logits
            out["vel"] = vel
        return out


def world_model_loss(occ_logits, pred_vel, target, known, pos_weight=6.0):
    """Masked binary cross-entropy on occupancy + masked Smooth-L1 on occupied-cell velocities."""
    w = known.unsqueeze(2)
    pw = torch.tensor(pos_weight, device=occ_logits.device, dtype=occ_logits.dtype)
    bce = F.binary_cross_entropy_with_logits(occ_logits, target[:, :, :2], pos_weight=pw, reduction="none")
    occ_loss = (bce * w).sum() / w.sum().clamp_min(1.0)
    occ_mask = (target[:, :, :1] > 0.5).to(pred_vel.dtype) * w
    vel_err = F.smooth_l1_loss(pred_vel, target[:, :, 2:4], reduction="none")
    vel_loss = (vel_err * occ_mask).sum() / occ_mask.sum().clamp_min(1.0)
    return occ_loss + vel_loss


def distillation_loss(z_student, z_teacher, observed_mask=None):
    """MSE latent alignment from sensor student encoder B to privileged GT encoder A."""
    diff = (z_student - z_teacher.detach()).pow(2)
    if observed_mask is None:
        return diff.mean()
    m = observed_mask.to(diff.dtype)
    return (diff * m).sum() / (m.sum() * z_student.shape[1]).clamp_min(1.0)


def trajectory_loss(trajs, mode_logits, gt_traj, valid_mask=None):
    """Winner-takes-all minADE regression + mode classification cross-entropy."""
    xy_err = (trajs[:, :, :, :2] - gt_traj[:, None, :, :2]).norm(dim=-1)
    if valid_mask is not None:
        m = valid_mask[:, None, :].to(xy_err.dtype)
        ade = (xy_err * m).sum(-1) / m.sum(-1).clamp_min(1.0)
    else:
        ade = xy_err.mean(-1)
    best = ade.argmin(dim=1)
    b_idx = torch.arange(trajs.shape[0], device=trajs.device)
    best_traj = trajs[b_idx, best]
    reg = F.smooth_l1_loss(best_traj, gt_traj, reduction="none")
    if valid_mask is not None:
        m = valid_mask.unsqueeze(-1).to(reg.dtype)
        reg_loss = (reg * m).sum() / (m.sum() * 4).clamp_min(1.0)
    else:
        reg_loss = reg.mean()
    cls_loss = F.cross_entropy(mode_logits, best)
    return reg_loss + 0.5 * cls_loss
