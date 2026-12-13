"""Shared scene Transformer. Predict current traffic participants at 2 Hz in the tractor frame."""
import torch
from torch import nn

from bev import agents
from bev.agent_net import EDGE_SCALE_M, RelAttn, nearest, rel_edges
from .interaction_data import STEPS


class SceneEncoder(nn.Module):
    """Query each vehicle in its current frame. Alternate road and traffic messages."""

    def __init__(self, width, layers, heads, independent):
        super().__init__()
        self.independent = independent
        self.actor = nn.Linear(agents.AGENT_F, width)
        self.rig = nn.Linear(4, width)
        self.link = nn.Linear(5, width)
        points = agents.MAP_POINTS * (agents.MAP_PT_F + 1)
        self.road = nn.Linear(points + agents.MAP_ATTR_F, width)
        self.spatial = nn.Sequential(nn.Linear(7, width), nn.SiLU(), nn.Linear(width, width))
        self.blocks = nn.ModuleList(RelAttn(width, heads) for _ in range(layers))
        self.norm = nn.LayerNorm(width)

    def neighbours(self, target, source, mask):
        d2 = (target[:, :, None, :2] - source[:, None, :, :2]).square().sum(-1)
        dist, indices = nearest(d2.masked_fill(~mask[:, None], torch.inf), 12)
        batch = torch.arange(source.shape[0], device=source.device)[:, None, None]
        edges = rel_edges(target, source[batch, indices])
        offset_m = edges[..., :2] * EDGE_SCALE_M
        embedding = self.spatial(torch.cat((edges, torch.asinh(offset_m)), -1))
        return (batch, indices), embedding, dist.isfinite()

    def forward(self, a_feat, a_pose, a_mask, rig, bodies, m_pose, m_feat, m_mask):
        actors = self.actor(a_feat)
        if not self.independent:
            ego = actors[:, :1] + self.rig(rig)[:, None]
            links = ego + self.link(bodies[..., 3:])
            actors = torch.cat((ego, actors[:, 1:], links), 1)
            a_pose = torch.cat((a_pose, bodies[..., :3]), 1)
            a_mask = torch.cat((a_mask, bodies[..., 5] > 0), 1)
            road = self.road(m_feat)
            lane_index, lane_edges, lane_mask = self.neighbours(a_pose, m_pose, m_mask)
            traffic_index, traffic_edges, traffic_mask = self.neighbours(a_pose, a_pose, a_mask)
            lanes = road[lane_index] + lane_edges
        for i, block in enumerate(self.blocks):
            if self.independent:
                context, mask = actors[:, :, None], a_mask[..., None]
            elif i % 2 == 0:
                context, mask = lanes, lane_mask
            else:
                context, mask = actors[traffic_index] + traffic_edges, traffic_mask
            actors = block(actors[:, :, None], context, mask).squeeze(2)
        return self.norm(actors)


class TrafficNet(nn.Module):
    def __init__(self, width=128, layers=4, heads=4, independent=False):
        super().__init__()
        self.encoder = SceneEncoder(width, layers, heads, independent)
        self.motion = nn.Sequential(nn.Linear(width, width), nn.GELU(), nn.Linear(width, STEPS*3))
        self.register_buffer("time", agents.STEP_S * torch.arange(1, STEPS+1))

    def forward(self, a_feat, a_pose, a_mask, rig, bodies, m_pose, m_feat, m_mask):
        scene = self.encoder(a_feat, a_pose, a_mask, rig, bodies, m_pose, m_feat, m_mask)
        delta = self.motion(scene[:, :a_feat.shape[1]]).float().unflatten(-1, (STEPS, 3)) * self.time[:, None]
        dx, dy, dv = delta.unbind(-1)
        v = a_feat[..., 12:13] * 10.
        direction = a_pose[..., 2:]
        c, s = direction.cos(), direction.sin()
        along = self.time * (v + dx)
        across = self.time * dy
        return torch.stack((a_pose[..., :1] + c*along - s*across,
                            a_pose[..., 1:2] + s*along + c*across,
                            (v + dv).clamp_min(0.)), -1)
