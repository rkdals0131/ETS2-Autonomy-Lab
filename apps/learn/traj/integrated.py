"""Continuous speed and lateral plans in a route frame, shared scene representation and value."""
from types import SimpleNamespace

import numpy as np
import torch
from torch import nn

from mppi import planner as P
from . import nets, scene as S, scorer

GRID = S.Grid(obj_route=True)
KNOTS = 8
COSTS = ("stop", "collide", "headway", "route", "comfort")
OUTCOMES = ("progress_m", *COSTS, "delay_m", "braking_mps2")


class Decoder:
    """Map lateral goals and acceleration requests to physical controls and coupled poses."""
    def __init__(self):
        self.cfg = P.Config()
        self.road = P.RoadMppi(self.cfg, graph=False)
        self.t = np.arange(self.cfg.horizon) * self.cfg.dt

    def frame(self, scene):
        v = float(scene["ego"].get("v", 0.))
        reach = v * GRID.horizon + .5 * self.cfg.accel_max * GRID.horizon**2 + P.PURSUIT_MIN_M
        if self.road.native:
            xy, hd, s, length = self.road.native.path(scene["route"], reach)
            return SimpleNamespace(xy=xy, heading=hd, s=s, length_given=length)
        return P.W.PathFrame.build(scene["route"], reach)

    def __call__(self, scene, actions, pf=None):
        cfg = self.cfg
        ego = scene["ego"]
        self.road._set_rig(ego)
        m = self.road.m
        v, a, angle = (float(ego.get(k, 0.)) for k in ("v", "a", "steer"))
        if pf is None:
            pf = self.frame(scene)
        request = np.stack([np.interp(self.t, np.arange(KNOTS), plan[:, 1]) for plan in actions])
        targets = self.lateral(pf, actions, request, v, a)
        u = P.tracker_seed(cfg, m, pf, v, a, angle, targets, None, None, requests=request)
        return u

    def lateral(self, pf, actions, request, v, a):
        distances = np.arange(1, KNOTS+1) * max(v, P.PURSUIT_MIN_M / P.PURSUIT_S)
        return np.stack([np.interp(pf.s, distances, plan[:, 0]) for plan in actions])

    def states(self, scene, u):
        ego = scene["ego"]
        trailer = ego.get("trailer") or {}
        start = [0., 0., 0., float(ego.get("hitch", 0.))]
        if trailer.get("second"):
            start.append(float(trailer["second"]["hitch"]))
        init = [float(ego.get(k, 0.)) for k in ("steer", "v", "a")]
        return P.rollout(self.cfg, self.road.m, torch.tensor(start), torch.tensor(init),
                         torch.as_tensor(u, dtype=torch.float32), bool(trailer))

    @staticmethod
    def paths(poses, speeds):
        return torch.cat((poses[..., :3], speeds[..., None]), -1).numpy()

    def rollout(self, scene, u):
        return self.paths(*self.states(scene, u)[:2])


def value(outcome):
    progress, *penalties, delay, _ = outcome.unbind(-1)
    return (progress-delay)/GRID.horizon - sum(penalties)


class Policy(nets.SceneEncoder):
    """Shared scene -> continuous corrections to motion clusters and plan-conditional returns."""
    def __init__(self, modes=6):
        super().__init__(obj_pt=GRID.obj_pt)
        self.register_buffer("anchors", torch.zeros(modes, KNOTS, 2))
        self.register_buffer("scale", torch.ones(2))
        self.propose = nn.Sequential(nn.Linear(128, 128), nn.SiLU(), nn.Linear(128, modes*KNOTS*2))
        self.assess = nn.Sequential(nn.Linear(128+KNOTS*6, 128), nn.SiLU(), nn.Linear(128, 128),
                                    nn.SiLU(), nn.Linear(128, len(OUTCOMES)+1))

    def actions(self, state):
        return self.anchors + self.propose(state).view(len(state), -1, KNOTS, 2) * self.scale

    def critic(self, state, actions, paths):
        z = state[:, None].expand(-1, actions.shape[1], -1)
        motion = paths[..., 1::2, :] / paths.new_tensor([S.DIST, S.DIST, 1., S.SPEED])
        scores = self.assess(torch.cat((z, (actions/self.scale).flatten(2), motion.flatten(2)), -1))
        return scores[..., 0], scores[..., 1:]


class Driver(P.SeedProvider):
    label = "learned"

    def __init__(self, checkpoint, rescore=False, device="cpu"):
        self.scorer = P.RoadMppi(P.Config(compiled=0), device=device, graph=False) if rescore else None
        ck = torch.load(checkpoint, map_location="cpu", weights_only=True)
        self.model = Policy(ck["modes"])
        self.model.load_state_dict(ck["model"])
        self.model.eval()
        self.decoder = Decoder()
        self.last = {}

    @torch.no_grad()
    def select(self, scene, pf=None):
        obs = scorer.scoring_inputs(scene, GRID)
        state = self.model.encode(*(torch.as_tensor(obs[k], dtype=torch.float32)[None] for k in S.INPUT_NAMES))
        actions = self.model.actions(state)
        controls = self.decoder(scene, actions[0].numpy(), pf)
        states = self.decoder.states(scene, controls)
        paths = self.decoder.paths(*states[:2])
        scores, predictions = self.model.critic(state, actions, torch.from_numpy(paths[None, :, 4::5]))
        choice = int(scores.argmax())
        self.last = dict(choice=choice, scores=scores[0].tolist(), outcomes=predictions[0, choice].sinh().tolist())
        if self.scorer is not None:
            road = self.scorer
            world = road.world(scene)
            branch = P.Branch("lane", "go", np.zeros_like(world["pf"].s), None, 0)
            branch_of = torch.zeros(len(controls), dtype=torch.long, device=road.device)
            rollout = [v.to(road.device) for v in states]
            u = torch.as_tensor(controls, dtype=torch.float32, device=road.device)
            cost, _, outside = road.costs(world, scene, *rollout, u, branch_of, [branch])
            allowed = outside <= P.BAND_ROUNDING_M
            if allowed.any():
                cost = cost.masked_fill(~allowed, torch.inf)
            choice = int(cost.argmin())
            self.last.update(learned_choice=self.last["choice"], choice=choice,
                             outcomes=predictions[0, choice].sinh().tolist())
        return controls[choice], paths[choice]

    def provide(self, ctx):
        return [P.Proposal(self.select(ctx["scene"], ctx["world"]["pf"])[0], None)]

    def solve(self, scene, preview=None):
        _, path = self.select(scene)
        self.last["branch"] = "learned"
        return tracking_answer(scene, path)

    def reset_episode(self, seed):
        if self.scorer is not None:
            self.scorer.reset_episode(seed)
        self.last = {}

    def warm(self):
        return 0.


def tracking_answer(scene, path):
    v = float(scene["ego"]["v"])
    traj = [[-.2, -max(.5, .2*v), 0., 0., v], [0., 0., 0., 0., v]]
    traj.extend([[(j+1)*.1, *path[j].tolist()] for j in range(1, len(path), 2)])
    return {"traj": traj}
