"""K future trajectories with probabilities per vehicle token (the tensors of bev/agents.py).

AgentForecaster:
- map tokens: a polyline subgraph (traj.nets.Subgraph) over each token's points in its own frame,
  plus its attributes;
- agent tokens: an MLP over each agent's own-frame features (bev/agents.py);
- relations are relative poses: for a target agent i and a source token j, the source's position
  in i's frame, the cos / sin of the heading difference and the distance (QCNet-style), embedded by
  an MLP and added to the source token as keys and values;
- `layers` rounds of: agent <- its `neighbours` nearest map tokens (by centroid; among tokens at the
  same distance the lower token index, so the token order of bev/agents.tensorize decides: a lane
  chunk and its scene lines often share a centroid), agent <- all agents;
- decoder: K mode queries per agent (agent token + a learned mode embedding) attend to the agent's
  map neighbours, then to each other (CrossAttnLayer over the K modes), and an MLP gives the
  residual to constant velocity in the agent's frame for every step and a mode logit.
forward returns (traj [B, A, K, T, 2] in the ego frame, logits [B, A, K]). dropout > 0 drops the
attention and FFN updates of every RelAttn layer while training.

loss: winner-takes-all over the modes (the mode with the smallest ADE over the valid steps takes a
Smooth-L1 position loss, beta 1 m) + cross-entropy of the logits on a target distribution over the
modes: the winner's index (cls_temp 0) or softmax(-ADE / cls_temp) (cls_temp in metres: modes about
as close as the winner share the target, so a standing vehicle whose modes all sit on it gets a
near-uniform target instead of an arbitrary index), then label smoothing. Each agent with a valid
step and a kind other than the ego counts with its weight (agent_weights: 1, or moving_weight for
an agent whose truth gets at least moving_m from where it is now); the sums are divided by the
total weight.
"""
import torch
import torch.nn.functional as F
from torch import nn

from bev import agents as AG
from traj.nets import Subgraph

EDGE_F = 5
EDGE_SCALE_M = 50.0
OUT_SCALE = (10.0, 5.0)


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


def rel_edges(tgt, src):
    """tgt [B, A, 3], src [B, A, N, 3] poses (x, y, yaw) -> [B, A, N, 5]."""
    c, s = torch.cos(tgt[..., 2])[..., None], torch.sin(tgt[..., 2])[..., None]
    dx = src[..., 0] - tgt[..., 0, None]
    dy = src[..., 1] - tgt[..., 1, None]
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    dyaw = src[..., 2] - tgt[..., 2, None]
    dist = torch.sqrt(lx * lx + ly * ly + 1e-6)
    return torch.stack([lx / EDGE_SCALE_M, ly / EDGE_SCALE_M, torch.cos(dyaw), torch.sin(dyaw), dist / EDGE_SCALE_M], -1)


def nearest(d2, k):
    """The k smallest values of d2 [..., N] and their indices, the lower index first among equal values."""
    # ONNX TopK keeps the lower index first among equal values (operator spec); torch.topk on the CPU does not,
    # and the TorchScript exporter has no stable Sort.
    if torch.onnx.is_in_onnx_export():
        return torch.topk(d2, k, dim=-1, largest=False)
    d2s, order = torch.sort(d2, dim=-1, stable=True)
    return d2s[..., :k], order[..., :k]


def _mlp(i, d):
    return nn.Sequential(nn.Linear(i, d), nn.LayerNorm(d), nn.GELU(), nn.Linear(d, d))


class RelAttn(nn.Module):
    """Pre-norm attention of queries [B, A, Q, D] over per-agent keys [B, A, N, D] with a mask
    [B, A, N], then an FFN; a query whose keys are all masked gets no attention update."""

    def __init__(self, d, heads=4, dropout=0.0):
        super().__init__()
        self.h, self.dh = heads, d // heads
        self.n_q, self.n_kv, self.n_ff = nn.LayerNorm(d), nn.LayerNorm(d), nn.LayerNorm(d)
        self.wq, self.wk, self.wv, self.wo = (nn.Linear(d, d) for _ in range(4))
        self.ff = nn.Sequential(nn.Linear(d, 2 * d), nn.GELU(), nn.Linear(2 * d, d))
        self.drop = nn.Dropout(dropout) if dropout > 0 else nn.Identity()

    def forward(self, q, kv, mask):
        b, a, nq, d = q.shape
        n = kv.shape[2]
        qh = self.wq(self.n_q(q)).view(b, a, nq, self.h, self.dh)
        kvn = self.n_kv(kv)
        kh = self.wk(kvn).view(b, a, n, self.h, self.dh)
        vh = self.wv(kvn).view(b, a, n, self.h, self.dh)
        score = torch.einsum("baqhd,banhd->baqhn", qh, kh) * (self.dh ** -0.5)
        score = score.float().masked_fill(~mask[:, :, None, None, :], -1e9)
        attn = torch.softmax(score, -1) * mask.any(-1)[:, :, None, None, None]
        out = torch.einsum("baqhn,banhd->baqhd", attn.to(vh.dtype), vh).reshape(b, a, nq, d)
        x = q + self.drop(self.wo(out))
        return x + self.drop(self.ff(self.n_ff(x)))


class AgentForecaster(nn.Module):
    def __init__(self, d=128, layers=3, heads=4, modes=6, neighbours=32, steps=AG.STEPS, dropout=0.0):
        super().__init__()
        self.arch = {"d": d, "layers": layers, "heads": heads, "modes": modes, "neighbours": neighbours, "steps": steps,
                     "dropout": dropout}
        self.k, self.steps, self.neighbours = modes, steps, neighbours
        self.map_sub = Subgraph(AG.MAP_PT_F + AG.MAP_ATTR_F, d // 2, d)
        self.map_attr = nn.Linear(AG.MAP_ATTR_F, d)
        self.agent_in = _mlp(AG.AGENT_F, d)
        self.edge_map = _mlp(EDGE_F, d)
        self.edge_agent = _mlp(EDGE_F, d)
        self.to_map = nn.ModuleList([RelAttn(d, heads, dropout) for _ in range(layers)])
        self.to_agents = nn.ModuleList([RelAttn(d, heads, dropout) for _ in range(layers)])
        self.mode_emb = nn.Parameter(torch.randn(modes, d) * 0.5)
        self.edge_dec = _mlp(EDGE_F, d)
        self.dec_map = RelAttn(d, heads, dropout)
        self.dec_modes = CrossAttnLayer(d, heads)
        self.norm = nn.LayerNorm(d)
        self.traj_out = nn.Sequential(nn.Linear(d, 2 * d), nn.GELU(), nn.Linear(2 * d, steps * 2))
        self.logit_out = nn.Sequential(nn.Linear(d, d), nn.GELU(), nn.Linear(d, 1))
        nn.init.normal_(self.traj_out[-1].weight, std=0.01)
        nn.init.zeros_(self.traj_out[-1].bias)
        self.register_buffer("times", torch.tensor(AG.TIMES[:steps], dtype=torch.float32), persistent=False)
        self.register_buffer("out_scale", torch.tensor(OUT_SCALE), persistent=False)

    def encode(self, a_feat, a_pose, a_mask, m_pts, m_pmask, m_attr, m_pose, m_mask):
        b, a = a_mask.shape
        pts = m_pts.shape[2]
        m_tok = self.map_sub(torch.cat([m_pts, m_attr[:, :, None].expand(-1, -1, pts, -1)], -1), m_pmask.float())
        m_tok = m_tok + self.map_attr(m_attr)
        d2 = (a_pose[:, :, None, :2] - m_pose[:, None, :, :2]).pow(2).sum(-1)
        d2 = d2.masked_fill(~m_mask[:, None, :], float("inf"))
        dist, nbr = nearest(d2, min(self.neighbours, m_mask.shape[1]))
        nmask = torch.isfinite(dist) & a_mask[..., None]
        gather = lambda t: torch.gather(t[:, None].expand(-1, a, -1, -1), 2, nbr[..., None].expand(-1, -1, -1, t.shape[-1]))
        n_pose = gather(m_pose)
        n_tok = gather(m_tok)
        e_map = self.edge_map(rel_edges(a_pose, n_pose))
        e_agent = self.edge_agent(rel_edges(a_pose, a_pose[:, None].expand(-1, a, -1, -1)))
        amask = a_mask[:, None, :].expand(-1, a, -1) & a_mask[..., None]
        x = self.agent_in(a_feat)
        for to_map, to_agents in zip(self.to_map, self.to_agents):
            x = to_map(x[:, :, None], n_tok + e_map, nmask)[:, :, 0]
            x = to_agents(x[:, :, None], x[:, None].expand(-1, a, -1, -1) + e_agent, amask)[:, :, 0]
        return x, n_tok, n_pose, nmask

    def forward(self, a_feat, a_pose, a_mask, m_pts, m_pmask, m_attr, m_pose, m_mask):
        x, n_tok, n_pose, nmask = self.encode(a_feat, a_pose, a_mask, m_pts, m_pmask, m_attr, m_pose, m_mask)
        b, a, d = x.shape
        q = x[:, :, None] + self.mode_emb[None, None]
        q = self.dec_map(q, n_tok + self.edge_dec(rel_edges(a_pose, n_pose)), nmask)
        q = self.norm(self.dec_modes(q.reshape(b * a, self.k, d), q.reshape(b * a, self.k, d)).view(b, a, self.k, d))
        res = self.traj_out(q).view(b, a, self.k, self.steps, 2).float() * self.out_scale
        v = (a_feat[..., 12].float() * 10.0).clamp_min(0.0)
        local = res.clone()
        local[..., 0] = local[..., 0] + v[:, :, None, None] * self.times
        c, s = torch.cos(a_pose[..., 2])[:, :, None, None], torch.sin(a_pose[..., 2])[:, :, None, None]
        traj = torch.stack([a_pose[..., 0, None, None] + c * local[..., 0] - s * local[..., 1],
                            a_pose[..., 1, None, None] + s * local[..., 0] + c * local[..., 1]], -1)
        logits = self.logit_out(q).squeeze(-1).float()
        return traj, logits


def target_mask(a_box, a_mask, fmask):
    """Agents that are prediction targets: valid, not the ego, at least one valid future step."""
    return a_mask & (a_box[..., 2] >= 0) & fmask.any(-1)


def agent_weights(a_pose, fut, fmask, tmask, moving_weight=1.0, moving_m=AG.MISS_M):
    """[B, A] loss weights: 0 off tmask, moving_weight where the farthest valid future point is at
    least moving_m from the position now, else 1."""
    d = (fut - a_pose[..., None, :2]).norm(dim=-1).masked_fill(~fmask, 0.0)
    moving = d.amax(-1) >= moving_m
    return tmask.float() * torch.where(moving, torch.full_like(d[..., 0], moving_weight), torch.ones_like(d[..., 0]))


def loss_fn(traj, logits, fut, fmask, tmask, w_cls=1.0, weight=None, cls_temp=0.0, smoothing=0.0):
    """See the module text. traj [B, A, K, T, 2], logits [B, A, K], fut [B, A, T, 2], fmask [B, A, T]
    bool, tmask [B, A] bool, weight [B, A] (None: tmask). Returns (loss, (regression, classification,
    minADE over tmask) as tensors)."""
    m = fmask.float()[:, :, None]
    n = m.sum(-1).clamp_min(1.0)
    diff = traj - fut[:, :, None]
    ade = (diff.norm(dim=-1) * m).sum(-1) / n
    win = ade.detach().argmin(-1)
    reg = (F.smooth_l1_loss(diff, torch.zeros_like(diff), reduction="none", beta=1.0).sum(-1) * m).sum(-1) / n
    reg = reg.gather(-1, win[..., None]).squeeze(-1)
    k = logits.shape[-1]
    if cls_temp > 0:
        target = torch.softmax(-ade.detach() / cls_temp, -1).reshape(-1, k)
    else:
        target = win.reshape(-1)
    cls = F.cross_entropy(logits.reshape(-1, k), target, reduction="none", label_smoothing=smoothing).view(win.shape)
    w = tmask.float() if weight is None else weight
    total = w.sum().clamp_min(1e-6)
    r, c = (reg * w).sum() / total, (cls * w).sum() / total
    t = tmask.float()
    min_ade = (ade.gather(-1, win[..., None]).squeeze(-1) * t).sum() / t.sum().clamp_min(1.0)
    return r + w_cls * c, (r.detach(), c.detach(), min_ade.detach())


INPUTS = ("a_feat", "a_pose", "a_mask", "m_pts", "m_pmask", "m_attr", "m_pose", "m_mask")


def parameter_count(net):
    return sum(p.numel() for p in net.parameters())


def from_arch(arch):
    return AgentForecaster(**arch)
