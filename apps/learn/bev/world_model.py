"""Hybrid Semantic BEV World Model & Query-Based Trajectory Planner."""
import functools
import math
import torch
import torch.nn as nn
import torch.nn.functional as F

from bev import grid as G


class GroupNorm(nn.GroupNorm):
    """Under autocast it runs in the autocast type (statistics still accumulate in fp32) instead of
    autocast's fp32, so the conv-norm-GELU chain does not round-trip through fp32."""

    def forward(self, x):
        if not torch.is_autocast_enabled(x.device.type):
            return super().forward(x)
        dtype = torch.get_autocast_dtype(x.device.type)
        with torch.autocast(x.device.type, enabled=False):
            return F.group_norm(x.to(dtype), self.num_groups, self.weight.to(dtype), self.bias.to(dtype), self.eps)


class ConvBlock(nn.Module):
    def __init__(self, c_in, c_out, stride=1):
        super().__init__()
        self.conv = nn.Conv2d(c_in, c_out, 3, stride=stride, padding=1, bias=False)
        self.norm = GroupNorm(min(8, c_out), c_out)
        self.act = nn.GELU()

    def forward(self, x):
        return self.act(self.norm(self.conv(x)))


class ResBlock(nn.Module):
    def __init__(self, channels):
        super().__init__()
        self.c1 = ConvBlock(channels, channels)
        self.c2 = nn.Conv2d(channels, channels, 3, padding=1, bias=False)
        self.n2 = GroupNorm(min(8, channels), channels)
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

    def __init__(self, d_model=128, steps=G.FUTURE_STEPS, c_full=0):
        super().__init__()
        self.steps = steps
        c_mid = d_model // 2
        self.up1 = ConvBlock(d_model + c_mid, c_mid)
        self.up2 = ConvBlock(c_mid, 48)
        self.refine = nn.Sequential(ConvBlock(48 + c_full, 48), ConvBlock(48, 48)) if c_full else None
        self.occ_out = nn.Conv2d(48, steps * 2, 1)
        self.vel_out = nn.Conv2d(48, steps * 2, 1)

    def forward(self, latent, skip, full=None):
        h = F.interpolate(latent, size=skip.shape[-2:], mode="bilinear", align_corners=False)
        h = self.up1(torch.cat([h, skip], dim=1))
        h = F.interpolate(h, size=(G.ROWS // 2, G.COLS // 2), mode="bilinear", align_corners=False)
        h = self.up2(h)
        h = F.interpolate(h, size=(G.ROWS, G.COLS), mode="bilinear", align_corners=False)
        if self.refine is not None:
            h = self.refine(torch.cat([h, full], dim=1))
        occ_logits = self.occ_out(h).view(h.shape[0], self.steps, 2, G.ROWS, G.COLS)
        vel = self.vel_out(h).view(h.shape[0], self.steps, 2, G.ROWS, G.COLS)
        return occ_logits, vel


@functools.lru_cache(maxsize=16)
def _sin_cos_2d(h, w, d_model, device, dtype=torch.float32):
    """[1, h * w, d_model], built once per (shape, device, dtype); a constant, not an autograd leaf."""
    assert d_model % 4 == 0
    quarter = d_model // 4
    with torch.inference_mode(False), torch.no_grad():
        omega = torch.exp(torch.arange(quarter, device=device, dtype=torch.float32) * (-math.log(10000.0) / quarter))
        ys = torch.linspace(-1.0, 1.0, h, device=device)
        xs = torch.linspace(-1.0, 1.0, w, device=device)
        gy, gx = torch.meshgrid(ys, xs, indexing="ij")
        ey = gy.reshape(-1, 1) * omega.unsqueeze(0)
        ex = gx.reshape(-1, 1) * omega.unsqueeze(0)
        return torch.cat([ey.sin(), ey.cos(), ex.sin(), ex.cos()], dim=-1).unsqueeze(0).to(dtype)


def _pos_2d(h, w, d_model, device, dtype=torch.float32):
    if torch.onnx.is_in_onnx_export() or torch.jit.is_tracing() or torch.compiler.is_compiling():
        return _sin_cos_2d.__wrapped__(h, w, d_model, device, dtype)
    return _sin_cos_2d(h, w, d_model, torch.device(device), dtype)


class CrossAttnLayer(nn.Module):
    """Cross-attention + FFN; the ONNX export gets explicit MatMul/Softmax (deterministic, any opset)."""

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
        bias = None if kv_mask is None else (~kv_mask[:, None, None, :]).to(qh.dtype) * (-1e9)
        if torch.onnx.is_in_onnx_export():
            scores = torch.matmul(qh, kh.transpose(-2, -1)) * (self.d_head ** -0.5)
            attn = torch.softmax(scores if bias is None else scores + bias, dim=-1)
            out = torch.matmul(attn, vh)
        else:
            out = F.scaled_dot_product_attention(qh, kh, vh, attn_mask=bias)
        out = out.transpose(1, 2).contiguous().view(b, nq, d)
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
        bev_tok = pooled.flatten(2).transpose(1, 2) + _pos_2d(h, w, d, pooled.device)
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


class LatentMixer(nn.Module):
    """Self-attention over the [B, D, 40, 20] latent cells, so a cell sees the whole grid (a car at
    30 m/s moves 180 m in 6 s, beyond the stem's receptive field)."""

    def __init__(self, d_model=128, layers=2, heads=4):
        super().__init__()
        self.layers = nn.ModuleList([CrossAttnLayer(d_model, heads=heads) for _ in range(layers)])

    def forward(self, latent):
        b, d, h, w = latent.shape
        tok = latent.flatten(2).transpose(1, 2) + _pos_2d(h, w, d, latent.device, latent.dtype)
        for layer in self.layers:
            tok = layer(tok, tok)
        return tok.transpose(1, 2).reshape(b, d, h, w)


OBJECT_NOW = slice(8, 12)      # C10 object occupancy at t (car, heavy, trailer, parked)
HEAVY_NOW = slice(9, 11)
VELOCITY_NOW = (12, 13)


def cv_prior(grid, steps=G.FUTURE_STEPS, step_s=G.FUTURE_STEP_S):
    """Every occupied cell of t moved by its own velocity channel (constant velocity, translation only):
    [B, steps, 2, H, W] (all, heavy and trailer), from the C10 grid alone."""
    b_, _, rows, cols = grid.shape
    dev = grid.device
    occ = (grid[:, OBJECT_NOW].amax(1) > 0.5)[:, None]
    heavy = (grid[:, HEAVY_NOW].amax(1) > 0.5)[:, None]
    vx = grid[:, VELOCITY_NOW[0]].float()[:, None] * G.SPEED_SCALE
    vy = grid[:, VELOCITY_NOW[1]].float()[:, None] * G.SPEED_SCALE
    t = step_s * torch.arange(1, steps + 1, device=dev, dtype=torch.float32)[None, :, None, None]
    i = torch.arange(rows, device=dev, dtype=torch.float32)[None, None, :, None]
    j = torch.arange(cols, device=dev, dtype=torch.float32)[None, None, None, :]
    ni = torch.floor((G.X_MIN + G.CELL * (i + 0.5) + vx * t - G.X_MIN) / G.CELL)
    nj = torch.floor((G.Y_MIN + G.CELL * (j + 0.5) + vy * t - G.Y_MIN) / G.CELL)
    ok = occ & (ni >= 0) & (ni < rows) & (nj >= 0) & (nj < cols)
    plane = rows * cols
    frame = (torch.arange(b_, device=dev)[:, None] * steps + torch.arange(steps, device=dev)[None]) * 2 * plane
    cell = (ni * cols + nj).clamp(-1, plane).int()
    dest = frame[:, :, None, None] + cell
    dummy = b_ * steps * 2 * plane
    flat = torch.zeros(dummy + 1, dtype=grid.dtype, device=dev)
    ones = torch.ones((), dtype=grid.dtype, device=dev).expand(dest.shape)
    flat.index_put_((torch.where(ok, dest, dummy).reshape(-1),), ones.reshape(-1))
    flat.index_put_((torch.where(ok & heavy, dest + plane, dummy).reshape(-1),), ones.reshape(-1))
    return flat[:dummy].view(b_, steps, 2, rows, cols)


class OccupancyForecaster(nn.Module):
    """Encoder A + latent mixer + occupancy world head: the world model without the plan head. A
    full-resolution feature of the grid (c_full channels, 0: none) joins the head at 0.5 m cells, so
    box edges need not come from the 2 m skip. With prior, cv_prior of the grid joins that feature and
    adds prior_gain (learned per step and plane) x (2 prior - 1) to the logits: the net learns the
    correction to constant velocity. encoder_a's parameter names are HybridBevWorldPlanner's."""

    def __init__(self, d_model=128, mixer_layers=2, heads=4, c_full=32, prior=False):
        super().__init__()
        self.prior = prior
        self.encoder_a = BevStemA(d_model=d_model)
        self.full_a = ConvBlock(len(G.CHANNELS), c_full) if c_full else None
        self.mixer = LatentMixer(d_model, mixer_layers, heads) if mixer_layers > 0 else nn.Identity()
        self.world_head = OccupancyWorldHead(d_model=d_model, c_full=c_full + (2 * G.FUTURE_STEPS if prior else 0))
        self.prior_gain = nn.Parameter(torch.full((1, G.FUTURE_STEPS, 2, 1, 1), 3.0)) if prior else None

    def forward(self, grid):
        latent, skip = self.encoder_a(grid)
        full = self.full_a(grid) if self.full_a is not None else None
        if not self.prior:
            return self.world_head(self.mixer(latent), skip, full)
        p = cv_prior(grid)
        full = torch.cat([full, p.flatten(1, 2).to(full.dtype)], 1) if full is not None else p.flatten(1, 2)
        occ, vel = self.world_head(self.mixer(latent), skip, full)
        return occ + self.prior_gain * (2 * p - 1), vel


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


@functools.lru_cache(maxsize=16)
def _scalar(value, device, dtype):
    with torch.inference_mode(False):
        return torch.tensor(value, device=device, dtype=dtype)


def world_model_loss(occ_logits, pred_vel, target, known, pos_weight=6.0):
    """Masked binary cross-entropy on occupancy + masked Smooth-L1 on occupied-cell velocities."""
    w = known.unsqueeze(2)
    if torch.compiler.is_compiling():
        pw = torch.tensor(pos_weight, device=occ_logits.device, dtype=occ_logits.dtype)
    else:
        pw = _scalar(pos_weight, occ_logits.device, occ_logits.dtype)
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
