"""Policy and value networks over the observation of contract C2 (contract.py, docs/38), in the
three structures of the size and structure study (docs/40, stage A):

- mlp: the flat 118 values into a multilayer perceptron (ReLU). The value is a second MLP of the
  same shape on the same input.
- slots (PolicyNet, the network since 2026-11-30): one small encoder with the same weights for
  every vehicle slot (Hoel 2018, docs/33), max-pooled per lane (followed, left, right) over the
  slots that hold a vehicle, concatenated with an embedding of the ego and lead values; actor and
  value heads on top.
- attn: the 18 vehicle slots and one ego token (the 24 ego and 4 lead values) as tokens: a slot
  token is a linear embedding of its 5 values plus a learned embedding of its position (lane x
  slot); a small pre-norm transformer encoder (2-4 layers, multi-head self-attention, GELU
  feed-forward) with a key padding mask for empty slots (the ego token is never masked, so no
  row is fully masked); the ego token's output, layer-normed, feeds the actor and value heads.

Every network has features(obs), actor (an nn.Sequential ending in the Linear to the 7 logits)
and critic (the modules only the value uses): forward(obs, mask) -> (logits, value) for PPO,
logits(obs, mask) for cloning, evaluation and the ONNX export. Invalid actions are masked to
contract.MASKED_LOGIT before the softmax or the argmax.

Sizes: PRESETS[structure][size] for size in SIZES (about 10k, 30k, 100k, 300k and 1M parameters
on the actor path: everything but the critic; actor_parameter_count). Checkpoints store the
structure and its arguments ("arch"); a checkpoint without them (before 2026-12-01) is today's
PolicyNet().
"""
import math

import torch
from torch import nn

import contract as C

STRUCTURES = ("mlp", "slots", "attn")
SIZES = ("10k", "30k", "100k", "300k", "1m")
SIZE_TARGETS = {"10k": 10_000, "30k": 30_000, "100k": 100_000, "300k": 300_000, "1m": 1_000_000}
SLOT_COUNT = C.OBS_LANES * C.OBS_SLOTS_PER_LANE

# Arguments per structure and size; actor-path parameter counts in the comments (test_learn checks
# they stay within 10 % of the target).
PRESETS = {
    "mlp": {
        "10k": dict(width=55, depth=2),       # 10,017
        "30k": dict(width=120, depth=2),      # 29,647
        "100k": dict(width=194, depth=3),     # 100,111
        "300k": dict(width=357, depth=3),     # 300,601
        "1m": dict(width=556, depth=4),       # 999,139
    },
    "slots": {   # slot encoder width w, ego encoder w, trunk 2w; today's PolicyNet is 64/64/128 (56,711)
        "10k": dict(slot_hidden=26, ego_hidden=26, trunk=52),       # 10,199
        "30k": dict(slot_hidden=46, ego_hidden=46, trunk=92),       # 29,999
        "100k": dict(slot_hidden=86, ego_hidden=86, trunk=172),     # 100,799
        "300k": dict(slot_hidden=150, ego_hidden=150, trunk=300),   # 300,607
        "1m": dict(slot_hidden=275, ego_hidden=275, trunk=550),     # 997,982
    },
    "attn": {    # model width d, layers, heads, feed-forward 2d
        "10k": dict(dim=22, layers=2, heads=2, ff=44),       # 10,105
        "30k": dict(dim=40, layers=2, heads=4, ff=80),       # 30,607
        "100k": dict(dim=60, layers=3, heads=4, ff=120),     # 95,767
        "300k": dict(dim=96, layers=4, heads=4, ff=192),     # 314,407
        "1m": dict(dim=172, layers=4, heads=4, ff=344),      # 994,683
    },
}


def masked_logits(logits, mask):
    """mask: 1 (or True) = allowed. Masked actions get MASKED_LOGIT."""
    return torch.where(mask > 0.5, logits, torch.full_like(logits, C.MASKED_LOGIT))


def _mlp(inputs, width, depth, outputs, activation):
    layers, n = [], inputs
    for _ in range(depth):
        layers += [nn.Linear(n, width), activation()]
        n = width
    return nn.Sequential(*layers, nn.Linear(n, outputs))


class _Net(nn.Module):
    """features(obs) -> h; actor(h) -> logits; critic(h) -> value."""

    def _init_heads(self):
        # Small initial logits: a near-uniform policy over the allowed actions (PPO from scratch).
        nn.init.orthogonal_(self.actor[-1].weight, 0.01)
        nn.init.zeros_(self.actor[-1].bias)
        nn.init.orthogonal_(self.critic[-1].weight, 1.0)
        nn.init.zeros_(self.critic[-1].bias)

    def forward(self, obs, mask=None):
        """Logits (masked when mask is given) and values [n]."""
        h = self.features(obs)
        logits = self.actor(h)
        if mask is not None:
            logits = masked_logits(logits, mask)
        return logits, self.critic(h).squeeze(-1)

    def logits(self, obs, mask):
        return masked_logits(self.actor(self.features(obs)), mask)


class MlpNet(_Net):
    def __init__(self, width=128, depth=2):
        super().__init__()
        self.arch = {"structure": "mlp", "size": None, "kwargs": dict(width=width, depth=depth)}
        self.actor = _mlp(C.OBS_SIZE, width, depth, C.ACTION_COUNT, nn.ReLU)
        self.critic = _mlp(C.OBS_SIZE, width, depth, 1, nn.ReLU)
        self._init_heads()

    def features(self, obs):
        return obs


class PolicyNet(_Net):
    """The slots structure. With its defaults it is the network of the checkpoints before
    2026-12-01 (106,248 parameters, 56,711 on the actor path)."""

    def __init__(self, slot_hidden=64, ego_hidden=64, trunk=128):
        super().__init__()
        self.arch = {"structure": "slots", "size": None,
                     "kwargs": dict(slot_hidden=slot_hidden, ego_hidden=ego_hidden, trunk=trunk)}
        self.slot = nn.Sequential(nn.Linear(C.OBS_SLOT, slot_hidden), nn.ReLU(),
                                  nn.Linear(slot_hidden, slot_hidden), nn.ReLU())
        self.ego = nn.Sequential(nn.Linear(C.OBS_EGO + C.OBS_LEAD, ego_hidden), nn.ReLU())
        joined = ego_hidden + C.OBS_LANES * slot_hidden
        self.actor = nn.Sequential(nn.Linear(joined, trunk), nn.Tanh(), nn.Linear(trunk, trunk), nn.Tanh(),
                                   nn.Linear(trunk, C.ACTION_COUNT))
        self.critic = nn.Sequential(nn.Linear(joined, trunk), nn.Tanh(), nn.Linear(trunk, trunk), nn.Tanh(),
                                    nn.Linear(trunk, 1))
        self._init_heads()

    def features(self, obs):
        n = obs.shape[0]
        ego = self.ego(obs[:, :C.OBS_VEHICLES_AT])
        slots = obs[:, C.OBS_VEHICLES_AT:].reshape(n, C.OBS_LANES, C.OBS_SLOTS_PER_LANE, C.OBS_SLOT)
        encoded = self.slot(slots)                                   # [n, lanes, slots, hidden]
        valid = slots[..., :1] > 0.5                                 # [n, lanes, slots, 1]
        # Max over the slots that hold a vehicle; a lane without one pools to zeros.
        pooled = torch.where(valid, encoded, torch.zeros_like(encoded)).amax(dim=2)
        return torch.cat([ego, pooled.reshape(n, -1)], dim=1)


class _Block(nn.Module):
    """A pre-norm transformer encoder layer written out (no fused fast path, so the TorchScript
    ONNX export and onnxruntime see plain MatMul, Softmax and LayerNormalization)."""

    def __init__(self, dim, heads, ff):
        super().__init__()
        if dim % heads:
            raise ValueError("dim must be a multiple of heads")
        self.heads, self.head_dim = heads, dim // heads
        self.norm1 = nn.LayerNorm(dim)
        self.qkv = nn.Linear(dim, 3 * dim)
        self.proj = nn.Linear(dim, dim)
        self.norm2 = nn.LayerNorm(dim)
        self.ff = nn.Sequential(nn.Linear(dim, ff), nn.GELU(), nn.Linear(ff, dim))

    def forward(self, x, bias):
        """x [n, T, dim]; bias [n, 1, 1, T]: 0 for a key that counts, MASKED_LOGIT for one that does not."""
        t, d = x.shape[1], x.shape[2]
        q, k, v = self.qkv(self.norm1(x)).reshape(-1, t, 3, self.heads, self.head_dim).permute(2, 0, 3, 1, 4).unbind(0)
        att = torch.matmul(q, k.transpose(-1, -2)) * (1.0 / math.sqrt(self.head_dim)) + bias
        y = torch.matmul(att.softmax(-1), v).transpose(1, 2).reshape(-1, t, d)
        x = x + self.proj(y)
        return x + self.ff(self.norm2(x))


class AttnNet(_Net):
    def __init__(self, dim=64, layers=3, heads=4, ff=128):
        super().__init__()
        self.arch = {"structure": "attn", "size": None, "kwargs": dict(dim=dim, layers=layers, heads=heads, ff=ff)}
        self.slot_in = nn.Linear(C.OBS_SLOT, dim)
        self.position = nn.Parameter(torch.randn(SLOT_COUNT, dim) * 0.02)   # lane x slot
        self.ego_in = nn.Linear(C.OBS_VEHICLES_AT, dim)
        self.blocks = nn.ModuleList([_Block(dim, heads, ff) for _ in range(layers)])
        self.norm = nn.LayerNorm(dim)
        self.actor = nn.Sequential(nn.Linear(dim, dim), nn.Tanh(), nn.Linear(dim, C.ACTION_COUNT))
        self.critic = nn.Sequential(nn.Linear(dim, dim), nn.Tanh(), nn.Linear(dim, 1))
        self._init_heads()

    def features(self, obs):
        slots = obs[:, C.OBS_VEHICLES_AT:].reshape(-1, SLOT_COUNT, C.OBS_SLOT)
        tokens = torch.cat([self.ego_in(obs[:, :C.OBS_VEHICLES_AT]).unsqueeze(1), self.slot_in(slots) + self.position], dim=1)
        valid = (slots[..., 0] > 0.5).float()                                # [n, 18]
        keep = torch.cat([torch.ones_like(valid[:, :1]), valid], dim=1)       # the ego token always counts
        bias = ((1.0 - keep) * C.MASKED_LOGIT)[:, None, None, :]             # [n, 1, 1, 19]
        for block in self.blocks:
            tokens = block(tokens, bias)
        return self.norm(tokens[:, 0])


CLASSES = {"mlp": MlpNet, "slots": PolicyNet, "attn": AttnNet}


def build(structure="slots", size=None, **kwargs):
    """A network of a structure, at a preset size (SIZES) and/or with explicit arguments."""
    if structure not in CLASSES:
        raise ValueError(f"structure must be one of {STRUCTURES}")
    args = dict(PRESETS[structure][size]) if size else {}
    args.update(kwargs)
    net = CLASSES[structure](**args)
    net.arch = {"structure": structure, "size": size, "kwargs": args}
    return net


class OnnxPolicy(nn.Module):
    """The exported graph: (obs, mask) -> masked logits."""

    def __init__(self, net):
        super().__init__()
        self.net = net

    def forward(self, obs, mask):
        return self.net.logits(obs, mask)


def parameter_count(net):
    return sum(p.numel() for p in net.parameters())


def actor_parameter_count(net):
    """Parameters on the path from the observation to the logits (all but the critic's)."""
    return parameter_count(net) - sum(p.numel() for p in net.critic.parameters())


def arch_of(net):
    return getattr(net, "arch", {"structure": "slots", "size": None, "kwargs": {}})


def save(path, net, action_set="all", **extra):
    """A checkpoint; action_set ("all" or "lane") is the action set it was trained with."""
    if action_set not in C.ACTION_SETS:
        raise ValueError(f"action_set must be one of {C.ACTION_SETS}")
    # Weights on the CPU whatever the training device (load maps to the CPU as well).
    state = net.state_dict()
    for k, v in state.items():
        state[k] = v.detach().cpu()
    torch.save({"model": state, "obs_size": C.OBS_SIZE, "actions": C.ACTIONS,
                "contract_version": C.CONTRACT_VERSION, "action_set": action_set, "arch": arch_of(net), **extra}, path)


def load(path):
    """(net on the CPU, checkpoint dict), whatever device wrote it; move the net with .to(device)."""
    data = torch.load(path, map_location="cpu", weights_only=False)
    if data.get("obs_size") != C.OBS_SIZE or tuple(data.get("actions", ())) != C.ACTIONS:
        raise ValueError(f"{path}: observation or actions differ from contract.py")
    arch = data.get("arch")
    # Before 2026-12-01 a checkpoint held today's PolicyNet with its defaults.
    net = build(arch["structure"], arch.get("size"), **arch.get("kwargs", {})) if arch else PolicyNet()
    net.load_state_dict(data["model"])
    data.setdefault("action_set", "all")
    data.setdefault("arch", arch_of(net))
    return net, data
