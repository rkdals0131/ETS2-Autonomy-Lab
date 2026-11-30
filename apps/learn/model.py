"""Policy and value network over the observation of contract C2 (contract.py, docs/38).

One small encoder with the same weights for every vehicle slot (Hoel 2018, docs/33), max-pooled
per lane (followed, left, right) over the slots that hold a vehicle, concatenated with an
embedding of the ego and lead features. Two heads: action logits and the state value. Invalid
actions are masked to contract.MASKED_LOGIT before the softmax or the argmax.
"""
import torch
from torch import nn

import contract as C


def masked_logits(logits, mask):
    """mask: 1 (or True) = allowed. Masked actions get MASKED_LOGIT."""
    return torch.where(mask > 0.5, logits, torch.full_like(logits, C.MASKED_LOGIT))


class PolicyNet(nn.Module):
    def __init__(self, slot_hidden=64, ego_hidden=64, trunk=128):
        super().__init__()
        self.slot = nn.Sequential(nn.Linear(C.OBS_SLOT, slot_hidden), nn.ReLU(),
                                  nn.Linear(slot_hidden, slot_hidden), nn.ReLU())
        self.ego = nn.Sequential(nn.Linear(C.OBS_EGO + C.OBS_LEAD, ego_hidden), nn.ReLU())
        joined = ego_hidden + C.OBS_LANES * slot_hidden
        self.actor = nn.Sequential(nn.Linear(joined, trunk), nn.Tanh(), nn.Linear(trunk, trunk), nn.Tanh(),
                                   nn.Linear(trunk, C.ACTION_COUNT))
        self.critic = nn.Sequential(nn.Linear(joined, trunk), nn.Tanh(), nn.Linear(trunk, trunk), nn.Tanh(),
                                    nn.Linear(trunk, 1))
        # Small initial logits: a near-uniform policy over the allowed actions (PPO from scratch).
        nn.init.orthogonal_(self.actor[-1].weight, 0.01)
        nn.init.zeros_(self.actor[-1].bias)
        nn.init.orthogonal_(self.critic[-1].weight, 1.0)
        nn.init.zeros_(self.critic[-1].bias)

    def features(self, obs):
        n = obs.shape[0]
        ego = self.ego(obs[:, :C.OBS_VEHICLES_AT])
        slots = obs[:, C.OBS_VEHICLES_AT:].reshape(n, C.OBS_LANES, C.OBS_SLOTS_PER_LANE, C.OBS_SLOT)
        encoded = self.slot(slots)                                   # [n, lanes, slots, hidden]
        valid = slots[..., :1] > 0.5                                 # [n, lanes, slots, 1]
        # Max over the slots that hold a vehicle; a lane without one pools to zeros.
        pooled = torch.where(valid, encoded, torch.zeros_like(encoded)).amax(dim=2)
        return torch.cat([ego, pooled.reshape(n, -1)], dim=1)

    def forward(self, obs, mask=None):
        """Logits (masked when mask is given) and values [n]."""
        h = self.features(obs)
        logits = self.actor(h)
        if mask is not None:
            logits = masked_logits(logits, mask)
        return logits, self.critic(h).squeeze(-1)

    def logits(self, obs, mask):
        return masked_logits(self.actor(self.features(obs)), mask)


class OnnxPolicy(nn.Module):
    """The exported graph: (obs, mask) -> masked logits."""

    def __init__(self, net):
        super().__init__()
        self.net = net

    def forward(self, obs, mask):
        return self.net.logits(obs, mask)


def parameter_count(net):
    return sum(p.numel() for p in net.parameters())


def save(path, net, action_set="all", **extra):
    """A checkpoint; action_set ("all" or "lane") is the action set it was trained with."""
    if action_set not in C.ACTION_SETS:
        raise ValueError(f"action_set must be one of {C.ACTION_SETS}")
    torch.save({"model": net.state_dict(), "obs_size": C.OBS_SIZE, "actions": C.ACTIONS,
                "contract_version": C.CONTRACT_VERSION, "action_set": action_set, **extra}, path)


def load(path):
    data = torch.load(path, map_location="cpu", weights_only=False)
    if data.get("obs_size") != C.OBS_SIZE or tuple(data.get("actions", ())) != C.ACTIONS:
        raise ValueError(f"{path}: observation or actions differ from contract.py")
    net = PolicyNet()
    net.load_state_dict(data["model"])
    data.setdefault("action_set", "all")
    return net, data
