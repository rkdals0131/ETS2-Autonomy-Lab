"""Continuous actions on the shared scene, rig and deployment contracts."""
import torch
from torch import nn
from torch.nn import functional as F

from . import v3
from .v3 import D, K, T, CFG, P, CrossAttnLayer, take

MODES = 4


def rollout(o, controls):
    """Approximate clutch engagement without altering the requested pedal target or braking."""
    # At launch the plant spends .18 s engaging, then transmits .30–.55 of drive
    # until the shaft catches idle. The observation has no gearbox or clutch state.
    speed = o["ego_hist"][:, -1, 3:4, None].clamp_min(0)
    request = controls[..., 1]
    gas = request.relu()
    free = speed + CFG.dt * (request.cumsum(-1) - request)
    launch = (1 - free.clamp_min(0) / 1.5).clamp(0, 1)
    delay = round((.18 + .048 + .018)/CFG.dt)
    engaged = F.pad(gas[..., :-delay], (delay, 0))
    transfer = .30 + .25 * (1 - launch)
    actual = request - launch * (gas - torch.minimum(gas, engaged) * transfer)
    return v3.rollout(o, torch.stack((controls[..., 0], actual), -1))


class V4Encoder(v3.Encoder):
    """Relative local attention followed by global signal and route conditioning."""
    def __init__(self):
        super().__init__()
        self.route = v3.embed(7 + 16*16)
        self.global_attention = CrossAttnLayer(D)

    def forward(self, o):
        tokens, valid = super().forward(o)
        road = o["corridor"][:, 30:190:10].flatten(1)
        route = self.route(torch.cat((o["corridor_meta"], road), -1).asinh().to(tokens.dtype))
        return self.global_attention(tokens + route[:, None], tokens, valid), valid


class V4Proposal(nn.Module):
    def __init__(self):
        super().__init__()
        self.queries = nn.Parameter(torch.randn(K, D) * .1)
        self.context = CrossAttnLayer(D)
        self.diversify = CrossAttnLayer(D)
        self.actions = nn.Linear(D, T*2)

    @staticmethod
    def decode(knots):
        # The actor and the future PPO sampler share this mapping from unconstrained actions.
        raw = F.interpolate(knots.flatten(0, 1).transpose(1, 2), size=80,
                            mode="linear", align_corners=False).transpose(1, 2)
        rate, gas = raw.tanh().unbind(-1)
        accel = gas * CFG.accel_max + gas.clamp_max(0) * (-CFG.accel_min-CFG.accel_max)
        return torch.stack((rate * P.STEER_RATE_MAX, accel), -1).view(-1, K, 80, 2)

    @staticmethod
    def distribution(knots, log_std):
        """PPO acts on latent knots. Score the sampled latent before tanh and interpolation."""
        return torch.distributions.Independent(torch.distributions.Normal(knots, log_std.exp()), 2)

    def forward(self, o, enc):
        q = self.context(self.queries.expand(len(enc[0]), -1, -1), *enc)
        knots = self.actions(self.diversify(q, q)).float().view(-1, K, T, 2)
        u = self.decode(knots)
        paths, angle = rollout(o, u)
        return knots, paths, u, angle


class V4World(nn.Module):
    """One set of scene trajectories per actor. Ego plans modulate intent probabilities."""
    def __init__(self):
        super().__init__()
        self.intent = nn.Parameter(torch.randn(MODES, D)*.1)
        self.decode = CrossAttnLayer(D)
        self.motion = nn.Sequential(nn.LayerNorm(D), nn.Linear(D, D), nn.SiLU(), nn.Linear(D, T*4+1))
        self.key = nn.Linear(D, 32)
        self.condition = nn.Linear(T*4, 32)
        self.register_buffer("temperature", torch.ones(2))
        self.register_buffer("times", torch.arange(1, T+1)*.5, persistent=False)
        self.legacy_motion = False
        nn.init.normal_(self.motion[-1].weight, std=.01)
        nn.init.zeros_(self.motion[-1].bias)

    def forward(self, o, enc, ids, paths):
        actors = take(enc[0], ids+5)
        q = actors[:, :, None] + self.intent
        modes = self.decode(q.flatten(1, 2), *enc).view_as(q)
        out = self.motion(modes).float()
        params = out[..., 1:].unflatten(-1, (T, 4))
        start = take(o["agents"][:, :, -1], ids)
        angle = take(o["poses"], ids+5)[..., 2, None, None]
        moving = params[:, :, 1:, :, :2] * 4
        logstd = params[..., 2:]
        if not self.legacy_motion:
            speed = start[..., 4, None, None].clamp_min(0)
            moving = torch.stack((moving[..., 0]+speed, moving[..., 1]), -1)
            logstd = logstd + self.times.float().log()[:, None]
        velocity = v3.local(moving, -angle)
        velocity = torch.cat((torch.zeros_like(velocity[:, :, :1]), velocity), 2)
        pos = start[:, :, None, None, :2] + velocity.cumsum(-2)*.5
        modes_xy = torch.cat((pos, velocity, logstd.clamp(-3, 4)), -1)
        logits = out[..., 0][:, None]
        if paths is not None:
            plans = self.condition(paths[..., :4].asinh().flatten(-2).to(actors.dtype))
            delta = plans @ self.key(modes).flatten(1, 2).transpose(1, 2)
            conditional = logits + delta.float().view(*paths.shape[:2], -1, MODES) / 32**.5
            logits = torch.cat((conditional, logits), 1)
        temp = self.temperature.float()[(start[..., 4] >= .5).long()]
        logits = logits / temp[:, None, :, None]
        return modes_xy[:, None].expand(-1, logits.size(1), -1, -1, -1, -1), logits, start[..., 6].bool()


def soft_risk(o, paths, ids, world):
    future, logits, active = world
    pred = future[:, 0]
    centers, yaw = v3.footprints(paths, o["rig_bodies"])
    delta = pred[:, None, ..., None, :2] - centers[:, :, None, None]
    vx, vy = pred[..., 2:4].unbind(-1)
    moving = vx.square()+vy.square() > .01
    heading = torch.where(moving, torch.atan2(vy, torch.where(moving, vx, 1.)),
                          take(o["poses"], ids+5)[..., 2, None, None])
    half = take(o["agent_attr"][..., :2], ids)[:, None, :, None, None, None]/2
    gap = v3.box_separation(delta, yaw[:, :, None, None], heading[:, None, ..., None], half, o["rig_bodies"])
    gap = gap.masked_fill(~active[:, None, :, None, None], 200.)
    prob = logits[:, :-1].softmax(-1)
    risk = (torch.sigmoid(-gap.amin(-1)*3) * prob).sum(-1).amax(-1)
    clearance = (gap.amin(-1)*prob).sum(-1).amin(-1)
    return risk, clearance


class V4Scorer(v3.Scorer):
    def __init__(self):
        super().__init__()
        self.value_weight.fill_(2.)
        self.courtesy_active.fill_(True)


class V4(nn.Module):
    architecture = "v4"

    def __init__(self):
        super().__init__()
        self.encoder = V4Encoder()
        self.proposal = V4Proposal()
        self.world = V4World()
        self.scorer = V4Scorer()

    @classmethod
    def from_checkpoint(cls, state):
        model = cls()
        model.world.legacy_motion = "motion_version" not in state
        model.load_state_dict(state["model"])
        return model

    def forward(self, o, hybrid=False, value_weight=None, empty=False):
        enc = self.encoder(o)
        knots, paths, u, angle = self.proposal(o, enc)
        return self.evaluate(o, enc, paths, u, angle, hybrid, value_weight, knots, empty)

    def evaluate(self, o, enc, paths, u, angle, hybrid=False, value_weight=None, knots=None, empty=False):
        forecast = {}
        if empty:
            features = v3.physics(o, paths, u)
        else:
            ids = v3.relevant(o, paths)
            short = paths[:, :, 4::5]
            world = self.world(o, enc, ids, short)
            features = v3.physics(o, paths, u, ids, world)
            risk, clearance = soft_risk(o, short, ids, world)
            features = torch.cat((risk[..., None], features[..., 1:2], clearance[..., None],
                                  features[..., 3:]), -1)
            forecast = dict(ids=ids, active=world[2], future=world[0][:, :K],
                            logits=world[1][:, :K], prior=world[1][:, -1])
        heads, scores = self.scorer(paths, u[..., 1], enc, features, hybrid, value_weight,
                                    v3.terminal_features(o, paths), v3.slow_contact(o, paths) if hybrid else None)
        choice = scores.argmax(1)
        applied = torch.stack((angle/P.WHEEL_PER_APPLIED, u[..., 1]), -1)
        return dict(knots=knots, paths=paths, controls=u, features=features, heads=heads, scores=scores,
                    choice=choice, traj=take(paths, choice), selected_controls=take(applied, choice),
                    **forecast)
