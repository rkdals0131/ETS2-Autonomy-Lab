"""Tractor-semitrailer kinematics of control/rig_model.hpp as batched PyTorch tensors.

State tensors have a last dimension of 4: x, y of the tractor's rear no-slip point P, tractor yaw,
hitch angle (tractor yaw - trailer yaw). Every function broadcasts over the leading dimensions, so
one call steps a whole batch of MPPI samples.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import torch

TWO_PI = 2 * math.pi
BOX_TRAILER_KINGPIN_AHEAD_OF_ORIGIN_M = 5.066
BOX_TRAILER_FRONT_AHEAD_OF_ORIGIN_M = 6.654
BOX_TRAILER_CHECK_POINT_BEHIND_ORIGIN_M = 7.045


@dataclass(frozen=True)
class RigModel:
    wheelbase_m: float = 3.126
    wheelbase_per_rad2: float = 0.276
    rear_point_behind_base_m: float = 0.0
    hitch_offset_m: float = 0.513
    front_per_unit: float = 0.698
    applied_max: float = 1.0
    trailer_wheelbase_m: float = 7.937
    front_m: float = 4.658
    rear_m: float = 2.0
    half_width_m: float = 1.25
    trailer_front_m: float = BOX_TRAILER_FRONT_AHEAD_OF_ORIGIN_M - BOX_TRAILER_KINGPIN_AHEAD_OF_ORIGIN_M
    trailer_rear_m: float = BOX_TRAILER_KINGPIN_AHEAD_OF_ORIGIN_M + BOX_TRAILER_CHECK_POINT_BEHIND_ORIGIN_M
    trailer_half_width_m: float = 1.275

    @staticmethod
    def raised() -> "RigModel":
        return RigModel()

    @staticmethod
    def tag_axle_lowered() -> "RigModel":
        return replace(RigModel(), wheelbase_m=3.747, wheelbase_per_rad2=0.070, rear_point_behind_base_m=0.592,
                       hitch_offset_m=-0.104, trailer_wheelbase_m=7.949)

    @staticmethod
    def named(name: str) -> "RigModel":
        return {"raised": RigModel.raised, "lowered": RigModel.tag_axle_lowered}[name]()

    def front_max(self) -> float:
        return self.applied_max * self.front_per_unit


def wrap(a: torch.Tensor) -> torch.Tensor:
    """std::remainder(a, 2 pi): the quotient rounds half to even, as torch.round does."""
    return a - TWO_PI * torch.round(a / TWO_PI)


def curvature(delta: torch.Tensor, m: RigModel) -> torch.Tensor:
    return torch.tan(delta) / (m.wheelbase_m + m.wheelbase_per_rad2 * delta * delta)


def rig_derivative(s: torch.Tensor, d, delta, m: RigModel, trailer: bool) -> torch.Tensor:
    w = d * curvature(delta, m)
    yaw, hitch = s[..., 2], s[..., 3]
    if trailer:
        h = w * (1 + m.hitch_offset_m * torch.cos(hitch) / m.trailer_wheelbase_m) - d * torch.sin(hitch) / m.trailer_wheelbase_m
    else:
        h = torch.zeros_like(hitch)
    return torch.stack((d * torch.cos(yaw), d * torch.sin(yaw), w.expand_as(yaw), h), dim=-1)


def rig_step(s: torch.Tensor, d, delta, ds, m: RigModel, trailer: bool) -> torch.Tensor:
    """One midpoint step of ds metres of P's travel in direction d (+1 forward, -1 reverse)."""
    d = torch.as_tensor(d, dtype=s.dtype, device=s.device)
    delta = torch.as_tensor(delta, dtype=s.dtype, device=s.device)
    ds = torch.as_tensor(ds, dtype=s.dtype, device=s.device)
    k1 = rig_derivative(s, d, delta, m, trailer)
    mid = s + k1 * (ds / 2).unsqueeze(-1)
    k2 = rig_derivative(mid, d, delta, m, trailer)
    out = s + k2 * ds.unsqueeze(-1)
    return torch.cat((out[..., :2], wrap(out[..., 2:])), dim=-1)


def base_pose(s: torch.Tensor, m: RigModel) -> torch.Tensor:
    """base_link x, y, yaw."""
    o = m.rear_point_behind_base_m
    return torch.stack((s[..., 0] + o * torch.cos(s[..., 2]), s[..., 1] + o * torch.sin(s[..., 2]), s[..., 2]), dim=-1)


def state_from_base(x: float, y: float, yaw: float, hitch: float, m: RigModel, dtype=torch.float64, device="cpu") -> torch.Tensor:
    o = m.rear_point_behind_base_m
    return torch.tensor([x - o * math.cos(yaw), y - o * math.sin(yaw), yaw, hitch], dtype=dtype, device=device)


def kingpin_pose(s: torch.Tensor, m: RigModel) -> torch.Tensor:
    """Fifth wheel x, y and the trailer's yaw."""
    c = m.hitch_offset_m
    return torch.stack((s[..., 0] - c * torch.cos(s[..., 2]), s[..., 1] - c * torch.sin(s[..., 2]), s[..., 2] - s[..., 3]), dim=-1)


def trailer_axle_pose(s: torch.Tensor, m: RigModel) -> torch.Tensor:
    k = kingpin_pose(s, m)
    L2 = m.trailer_wheelbase_m
    return torch.stack((k[..., 0] - L2 * torch.cos(k[..., 2]), k[..., 1] - L2 * torch.sin(k[..., 2]), k[..., 2]), dim=-1)
