"""Shared scene Transformer. Predict current traffic participants at 2 Hz in the tractor frame."""
import torch
from torch import nn

from bev import agents
from bev.agent_net import rel_edges
from model import _Block
from .interaction_data import STEPS


def pose_features(pose):
    yaw = pose[..., 2:]
    return torch.cat((pose[..., :2] / 50., yaw.cos(), yaw.sin()), -1)


class SceneEncoder(nn.Module):
    def __init__(self, width, layers, heads, independent):
        super().__init__()
        self.independent = independent
        self.actor = nn.Linear(agents.AGENT_F + 4, width)
        self.rig = nn.Linear(16, width)
        points = agents.MAP_POINTS * (agents.MAP_PT_F + 1)
        self.road = nn.Linear(points + agents.MAP_ATTR_F + 4, width)
        self.geometry = nn.Sequential(nn.Linear(5, 16), nn.SiLU(), nn.Linear(16, heads))
        self.blocks = nn.ModuleList(_Block(width, heads, 2*width) for _ in range(layers))
        self.norm = nn.LayerNorm(width)

    def forward(self, a_feat, a_pose, a_mask, rig, m_pose, m_feat, m_mask):
        actors = self.actor(torch.cat((a_feat, pose_features(a_pose)), -1))
        if self.independent:
            # A length-one sequence keeps each target's pose and history, without its neighbours.
            tokens = actors.flatten(0, 1).unsqueeze(1)
            bias = 0.
        else:
            ego = actors[:, :1] + self.rig(rig)[:, None]
            road = self.road(torch.cat((m_feat, pose_features(m_pose)), -1))
            tokens = torch.cat((ego, actors[:, 1:], road), 1)
            poses = torch.cat((a_pose, m_pose), 1)
            edges = rel_edges(poses, poses[:, None])
            valid = torch.cat((a_mask, m_mask), 1)
            bias = self.geometry(edges).permute(0, 3, 1, 2).masked_fill(~valid[:, None, None], -torch.inf)
        for block in self.blocks:
            tokens = block(tokens, bias)
        if self.independent:
            tokens = tokens.reshape_as(actors)
        return self.norm(tokens)


class TrafficNet(nn.Module):
    def __init__(self, width=128, layers=4, heads=4, independent=False):
        super().__init__()
        self.encoder = SceneEncoder(width, layers, heads, independent)
        self.motion = nn.Sequential(nn.Linear(width, width), nn.GELU(), nn.Linear(width, STEPS*3))
        self.register_buffer("time", agents.STEP_S * torch.arange(1, STEPS+1))

    def forward(self, a_feat, a_pose, a_mask, rig, m_pose, m_feat, m_mask):
        scene = self.encoder(a_feat, a_pose, a_mask, rig, m_pose, m_feat, m_mask)
        states = scene[:, :a_feat.shape[1]]
        delta = self.motion(states).float().unflatten(-1, (STEPS, 3)) * self.time[:, None]
        dx, dy, dv = delta.unbind(-1)
        v = a_feat[..., 12:13] * 10.
        direction = a_pose[..., 2:]
        c, s = direction.cos(), direction.sin()
        along = self.time * (v + dx)
        across = self.time * dy
        return torch.stack((a_pose[..., :1] + c*along - s*across,
                            a_pose[..., 1:2] + s*along + c*across,
                            (v + dv).clamp_min(0.)), -1)
