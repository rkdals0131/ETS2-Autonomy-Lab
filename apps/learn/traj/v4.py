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
        self.local_steering = None
        self.local_accel = None
        self.lane_response = None

    def enable_modes(self):
        # Query preferences are initial values only. No route rule selects a query.
        self.lane_response = nn.Parameter(torch.zeros(6, T))
        preference = torch.zeros(K, 2)
        preference[:3, 0] = torch.tensor([.8, 1., 1.2])
        preference[3:6, 1] = preference[:3, 0]
        self.lane_gain = nn.Parameter(preference)
        braking = torch.zeros(K)
        braking[-2:] = torch.tensor([-.6, -1.5])/(-CFG.accel_min)
        self.braking = nn.Parameter(braking.atanh())
        self.residual_scale = nn.Parameter(torch.tensor([.05, .15]))

    @staticmethod
    def speed_basis(o):
        speed = (o["ego_hist"][:, -1, 3:4].float()/5).clamp(0, 5)
        return (1-(speed-torch.arange(6, device=speed.device)).abs()).relu()

    @staticmethod
    def lateral_features(o):
        # Signed near-field offsets and wheel state. Reflecting the scene negates all features.
        c = o["corridor"][:, 30:91:4].float()
        ego = o["ego_hist"][:, -1].float()
        y = c[..., 1]/(1+c[..., 4].abs()*.1)
        local = torch.cat((ego[:, 6:7]*10, y), -1)
        basis = V4Proposal.speed_basis(o)
        return (basis[:, :, None]*local[:, None]).flatten(1)

    def enable_local_steering(self):
        self.local_steering = nn.Linear(6*17, T, bias=False)

    @staticmethod
    def speed_features(o, approach=True):
        # Speed errors at metre stations include the stop and curvature speed profile.
        cap = o["corridor"][:, 30:111:10, 15].float()
        v = o["ego_hist"][:, -1, 3:4].float()
        gap = ((cap-v)/cap.clamp_min(3.)).clamp(-1., 1.)
        positive = gap.relu()
        parts = [positive, positive.square(), positive.pow(3), gap.clamp_max(0),
                 (cap-v).clamp(-10, 0)/10, (1-cap/3).relu()]
        if approach:
            line = o["corridor_meta"][:, 1:2].float()
            distances = torch.arange(1, 7, device=v.device)*CFG.stop_margin_m
            proximity = (1-line.clamp_min(0)/distances).relu()
            parts.extend((proximity, proximity*v/5))
        return torch.cat(parts, -1)

    def enable_local_accel(self, width=6*9+12):
        self.local_accel = nn.Linear(width, T, bias=False)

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
        if self.local_steering is not None:
            features = self.lateral_features(o).to(self.local_steering.weight.dtype)
            steer = self.local_steering(features).float()[:, None]
            # The common steering prediction is in normalized rate units. Queries refine it.
            rate_scale, gas_scale = .05, .15
            if self.lane_response is not None:
                adjacent = o["corridor"][:, 30, 8:10].float()
                offset = adjacent @ self.lane_gain.float().T
                response = self.speed_basis(o) @ self.lane_response.float()
                steer = steer + offset[..., None]*response[:, None]
                rate_scale, gas_scale = self.residual_scale.float().unbind()
            gas = knots[..., 1]
            if self.local_accel is not None:
                speed = self.speed_features(o, self.local_accel.in_features > 54).to(self.local_accel.weight.dtype)
                gas = self.local_accel(speed).float()[:, None] + gas_scale*gas
                if self.lane_response is not None:
                    gas = gas + self.braking.float()[None, :, None]
            knots = torch.stack((steer + rate_scale*knots[..., 0], gas), -1)
        u = self.decode(knots)
        paths, angle = rollout(o, u)
        return knots, paths, u, angle


class IntentProposal(v3.Proposal):
    """Track lane-relative intents with bounded corrections in metres and m/s²."""
    def __init__(self):
        super().__init__()
        # Each longitudinal profile has its own keep and adjacent-lane queries.
        self.register_buffer("duration", torch.tensor([3., 5., 3., 5., 5.]).repeat_interleave(3))
        nn.init.normal_(self.knots.weight, std=.003)
        nn.init.zeros_(self.knots.bias)

    def lateral_profile(self, ref, at, residual):
        start = v3.project(ref, ref.new_zeros(len(ref), 1, 2))[1][..., None]
        side = self.side[None, :, None]
        adjacent = torch.where(side > 0, at[..., 8], at[..., 9])
        target = torch.where(side == 0, 0., adjacent)
        seconds = torch.arange(1, 9, device=ref.device)
        duration = torch.cat((self.duration, self.duration.new_ones(1)*3))
        t = (seconds / duration[:, None]).clamp_max(1.)
        blend = t.square()*(3-2*t)
        lateral = start + (target-start)*blend + .35*residual.tanh()
        dense = F.interpolate(torch.cat((start.expand(-1, K, -1), lateral), -1),
                              size=81, mode="linear", align_corners=True)
        return lateral, dense

    def requests(self, o, residual):
        v = o["ego_hist"][:, -1, 3:4].float()
        ref = o["corridor"]
        seconds = torch.arange(1, 9, device=v.device)
        cap = take(ref, v3.station(ref, v*seconds).round().long())[..., 15]
        cruise = ((cap-v)/seconds).clamp(CFG.accel_min, CFG.accel_max)
        agents = o["agents"][:, :, -1]
        gap = agents[..., 0]-o["agent_attr"][..., 0]/2-v3.scorer.EGO_FRONT_M
        lead = (agents[..., 6] > 0) & (agents[..., 2] > .7) & (gap > 0) & (agents[..., 1].abs() < 2.2)
        distance, index = gap.masked_fill(~lead, torch.inf).min(1, keepdim=True)
        closing = (agents[..., 4].gather(1, index).square()-v.square())/(2*(distance-CFG.lead_gap_m).clamp_min(.5))
        follow = torch.where(lead.any(1, keepdim=True), torch.minimum(cruise, closing), cruise.clamp_max(0))
        line = o["corridor_meta"][:, 1:2]
        stop = -v.square()/(2*(line-CFG.accel_lag_s*v-CFG.stop_margin_m).clamp_min(.1))
        brake = torch.where(line < 1e4, stop, -v/4)
        profiles = torch.stack((cruise, cruise.clamp_max(.5), cruise.clamp_max(-.6),
                                cruise.clamp_max(-1.5), follow), 1)
        base = torch.cat((profiles.repeat_interleave(3, 1), brake[:, None].expand(-1, 1, 8)), 1)
        command = (base+.4*residual[..., 1].tanh()).clamp(CFG.accel_min, CFG.accel_max)
        return torch.cat((command[:, :-1], command[:, -1:].clamp_max(0)), 1)

    def simulate(self, o, controls, articulated):
        return rollout(o, controls)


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


def physical_quality(feat, progress, emergency):
    comfort = (-.15*feat[..., 10]-.6*(feat[..., 11]-1.2).relu().square()
               -.45*feat[..., 12]-.80*feat[..., 13]).exp()
    comfort = (comfort-.2*emergency).clamp_min(0.)
    return torch.stack((progress, comfort, ((3-feat[..., 4])/2).clamp(0, 1), (-.5*feat[..., 14]).exp()), -1)


def driving_score(safety, quality):
    """Development-only empty-road comparison. No actor courtesy or terminal value."""
    progress, comfort, _, continuity = quality.unbind(-1)
    return safety.prod(-1)*(.1+.9*(3*progress+2.5*comfort+.5*continuity)/6)


def predicted_safe(f):
    return (f[..., 5] <= .05) & (f[..., 6:8] == 0).all(-1) & (f[..., 15] == 0)


def oracle_scores(features):
    """Prefer feasible plans. If all miss the edge, retain the teacher's graded edge cost."""
    f = features
    feasible = predicted_safe(f)
    legal = (f[..., 6:8] == 0).all(-1) & (f[..., 15] == 0)
    edge = torch.where(feasible, 1., (-3*f[..., 5]).exp())
    weight = torch.where(feasible.any(-1, keepdim=True), feasible.float(), legal*edge)
    quality = physical_quality(f, f[..., 9], False)
    return driving_score((weight*(-.2*f[..., 8]).exp())[..., None], quality)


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
        self.milestone_one = False
        self.oracle = False

    @classmethod
    def from_checkpoint(cls, state):
        model = cls()
        if "proposal.duration" in state["model"]:
            model.proposal = IntentProposal()
        model.milestone_one = state.get("milestone") == 1
        model.world.legacy_motion = "motion_version" not in state
        if "proposal.local_steering.weight" in state["model"]:
            model.proposal.enable_local_steering()
        if "proposal.local_accel.weight" in state["model"]:
            model.proposal.enable_local_accel(state["model"]["proposal.local_accel.weight"].shape[1])
        if "proposal.lane_response" in state["model"]:
            model.proposal.enable_modes()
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
        if self.oracle:
            scores = oracle_scores(features)
        elif self.milestone_one:
            scores = driving_score(heads[..., :4], heads[..., 4:8])
        choice = scores.argmax(1)
        applied = torch.stack((angle/P.WHEEL_PER_APPLIED, u[..., 1]), -1)
        return dict(knots=knots, paths=paths, controls=u, features=features, heads=heads, scores=scores,
                    choice=choice, traj=take(paths, choice), selected_controls=take(applied, choice),
                    **forecast)
