"""Independent candidate queries and causal per-vehicle response forecasts."""
from collections import deque

import numpy as np
import torch
from torch import nn

from . import nets, road_teacher, scene as S, scorer
from .integrated import KNOTS, COSTS, tracking_answer
from .v2_data import GRID, INPUTS, CoupledDecoder, observations, plan_history


def transition(d, paths):
    error, prior, age = d["previous_plan"].unbind(-1)
    current = d["ego"][:, 1:2] * S.ACC
    first = (paths[:, :, 0, 3] - d["ego"][:, :1]*S.SPEED) / GRID.times[0]
    change = first - prior[:, None]
    response = first - current
    valid = age[:, None] > 0
    features = torch.stack((first, change, response, error[:, None].expand_as(first)), -1)
    return features, valid


def transition_cost(d, paths):
    changes, valid = transition(d, paths)
    age = d["previous_plan"][:, 2:3]
    delta = changes[..., 1] / torch.where(valid, age, 1.)
    response = changes[..., 2] / GRID.times[0]
    return valid * scorer.Weights().jerk * (delta.square() + response.square())


class Policy(nn.Module):
    def __init__(self, modes=6, dim=64, temporal_rank=False):
        super().__init__()
        self.register_buffer("anchors", torch.zeros(modes, KNOTS, 2))
        self.register_buffer("scale", torch.ones(2))
        self.register_buffer("time", torch.as_tensor(GRID.times, dtype=torch.float32))
        self.road = nets.Subgraph(S.MAP_PT, dim, dim)
        self.road_attr = nn.Linear(S.MAP_ATTR, dim)
        self.car = nn.Linear(GRID.obj_pt+1, dim)
        self.past = nn.Linear(7, dim)
        self.temporal = nn.GRU(dim, dim, batch_first=True)
        self.types = nn.ModuleDict({key: nn.Linear(size, dim) for key, size in (
            ("ego", 11), ("bodies", 8), ("obj_attr", S.OBJ_ATTR), ("light", S.LIGHT_F),
            ("junction", S.JUNCTION_F), ("conflict", S.CONFLICT_F), ("goal", S.GOAL_F))})
        layer = nn.TransformerEncoderLayer(dim, 4, dim*2, dropout=0., batch_first=True)
        self.scene = nn.TransformerEncoder(layer, 2, enable_nested_tensor=False)
        self.anchor_query = nn.Linear(KNOTS*2, dim)
        self.motion_query = nn.Linear(KNOTS*2 + GRID.steps*4, dim)
        self.attend = nn.MultiheadAttention(dim, 4, batch_first=True)
        self.generate = nn.Sequential(nn.Linear(dim, dim), nn.SiLU(), nn.Linear(dim, KNOTS*2))
        self.evaluate = nn.Sequential(nn.Linear(dim, dim), nn.SiLU(), nn.Linear(dim, 1+len(COSTS)))
        self.free_motion = nn.Linear(dim, GRID.steps*2)
        self.condition = nn.Linear(dim, 24)
        self.reaction = nn.GRU(6, 24, batch_first=True)
        self.shift = nn.Linear(24, 1)
        self.replan = nn.Sequential(nn.Linear(dim+4, dim), nn.SiLU(), nn.Linear(dim, 1)) if temporal_rank else None

    def encode(self, d):
        def temporal(seq):
            shape = seq.shape
            _, state = self.temporal(seq.flatten(0, -3).flip(1))
            return state.view(*shape[:-2], -1)

        ego = self.types["ego"](d["ego"][:, :11]) + temporal(self.past(d["history"]))
        points = torch.cat((d["obj_pts"], d["obj_mask"][..., None]), -1)
        actors = temporal(self.car(points)) + self.types["obj_attr"](d["obj_attr"])
        road = self.road(d["map_pts"], d["map_mask"]) + self.road_attr(d["map_attr"])
        tokens = [ego[:, None], actors, road, self.types["bodies"](d["bodies"])]
        masks = [torch.ones_like(d["goal_mask"][:, None]), d["obj_mask"][:, :, 0],
                 d["map_mask"].amax(-1), d["bodies"][..., 7]]
        for key in ("light", "junction", "conflict", "goal"):
            tokens.append(self.types[key](d[key]).reshape(len(ego), -1, ego.shape[-1]))
            masks.append(d[key+"_mask"].reshape(len(ego), -1))
        pad = torch.cat(masks, 1) == 0
        return self.scene(torch.cat(tokens, 1), src_key_padding_mask=pad), pad

    def read(self, scene, query):
        tokens, pad = scene
        q = tokens[:, :1] + query
        return q + self.attend(q, tokens, tokens, key_padding_mask=pad, need_weights=False)[0]

    def actions(self, scene):
        query = self.anchor_query((self.anchors/self.scale).flatten(1))
        residual = self.generate(self.read(scene, query)).unflatten(-1, (KNOTS, 2))
        return self.anchors + residual*self.scale

    def traffic(self, scene, d, paths):
        """Predict the base track and the signed change along the track for each plan prefix."""
        b, k, t, _ = paths.shape
        tokens, pad = scene
        bi, oi = (~pad[:, 1:1+GRID.objects]).nonzero(as_tuple=True)
        actor = tokens[bi, 1+oi]
        now = d["obj_pts"][bi, oi, 0]
        heading = now[:, 2:4]
        speed = now[:, 4:5]*S.SPEED
        velocity = heading*speed
        cv = now[:, None, :2]*S.POS + velocity[:, None]*self.time[:, None]
        base = cv + self.free_motion(actor).view(-1, t, 2)*self.time[:, None]
        if not len(actor):
            return bi, oi, base, paths.new_zeros(0, k, t)

        plans = paths[bi]
        rel = plans[..., :2] - cv[:, None]
        c, s = heading[:, 0, None, None], heading[:, 1, None, None]
        yaw, v = plans[..., 2:].unbind(-1)
        along = c*rel[..., 0]+s*rel[..., 1]
        across = c*rel[..., 1]-s*rel[..., 0]
        features = torch.stack((along/S.POS, across/4, yaw.cos()*c+yaw.sin()*s,
                                yaw.sin()*c-yaw.cos()*s, v/S.SPEED, (v-speed[..., None])/S.SPEED), -1)
        h = self.condition(actor).repeat_interleave(k, 0)[None]
        seq, _ = self.reaction(features.flatten(0, 1), h)
        offset = self.shift(seq).reshape(-1, k, t) * self.time
        return bi, oi, base, offset

    def motion_features(self, scene, action, paths):
        motion = paths/paths.new_tensor([S.DIST, S.DIST, 1., S.SPEED])
        query = self.motion_query(torch.cat(((action/self.scale).flatten(2), motion.flatten(2)), -1))
        return self.read(scene, query)

    def assess(self, scene, d, action, paths):
        features = self.motion_features(scene, action, paths)
        result = self.evaluate(features)
        base = result[..., 0]
        if self.replan is not None:
            changes, valid = transition(d, paths)
            base = base + valid*self.replan(torch.cat((features, changes), -1)).squeeze(-1)
        traffic = self.traffic(scene, d, paths)
        bi, _, _, offset = traffic
        lost = result.new_zeros(result.shape[:2]).index_add(0, bi, (-offset[..., -1]).relu())
        return base, result[..., 1:], lost, traffic


class Driver:
    def __init__(self, checkpoint, empty_road_filter=False, carry_plan=False, explicit_cost=False):
        ck = torch.load(checkpoint, map_location="cpu", weights_only=True)
        self.empty_road_filter = empty_road_filter or carry_plan or explicit_cost or ck.get("rank_feasible", False)
        self.explicit_cost = explicit_cost
        self.carry_plan = carry_plan
        self.previous = None
        self.road_limits = ck.get("road_limits", False)
        self.net = Policy(temporal_rank=ck.get("temporal_rank", False))
        if explicit_cost and self.net.replan is not None:
            raise ValueError("use the frozen base checkpoint for explicit transition costs")
        self.uses_plan = explicit_cost or self.net.replan is not None
        self.net.load_state_dict(ck["model"])
        self.net.eval()
        self.decoder = CoupledDecoder()
        self.past = deque(maxlen=21)
        self.last_plan = None
        self.last = {}

    @torch.inference_mode()
    def propose(self, scene, past):
        obs = observations(scene, past, self.road_limits)
        d = {k: torch.as_tensor(obs[k], dtype=torch.float32)[None] for k in INPUTS}
        if self.uses_plan:
            d["previous_plan"] = torch.from_numpy(plan_history(self.last_plan, scene))[None]
        state = self.net.encode(d)
        return obs, state, d, self.net.actions(state)

    @torch.inference_mode()
    def rank(self, state, d, actions, paths):
        motions = torch.from_numpy(paths[None, :, 4::5])
        base, _, lost, response = self.net.assess(state, d, actions, motions)
        if self.explicit_cost:
            base = base - transition_cost(d, motions)
        scores = base - lost / GRID.horizon
        self.last = dict(branch="v2", choice=int(scores.argmax()), without_response=int(base.argmax()),
                         scores=scores[0].tolist(), delay_m=lost[0].tolist())
        return response

    def evaluate_candidates(self, scene, obs, state, d, actions):
        if self.empty_road_filter:
            if scene["objects"]:
                raise ValueError("empty road filter cannot evaluate traffic")
            paths, checks = road_teacher.inspect_plans(self.decoder, scene, actions[0].numpy())
        else:
            paths = self.decoder.rollout(scene, self.decoder(scene, actions[0].numpy()))
        response = self.rank(state, d, actions, paths)
        ok = None
        if self.empty_road_filter:
            terms, _ = scorer.costs(paths[:, 4::5], np.zeros(len(paths)), GRID.times, obs)
            ok = road_teacher.eligible(checks, terms["stop"], terms["collide"])
            self.last.update(eligible=int(ok.sum()), learned_choice=self.last["choice"])
            if ok.any():
                self.last["choice"] = int(np.where(ok, self.last["scores"], -np.inf).argmax())
        return paths, response, ok

    def predict(self, scene, past):
        obs, state, d, actions = self.propose(scene, past)
        fresh = actions.shape[1]
        if self.previous is not None:
            start, plan = self.previous
            age = scene["t"] - start
            if 0 < age < GRID.horizon:
                knots = np.arange(KNOTS)
                shifted = np.column_stack([np.interp(knots + age, knots, col) for col in plan.T])
                actions = torch.cat((actions, actions.new_tensor(shifted)[None, None]), dim=1)
        paths, response, ok = self.evaluate_candidates(scene, obs, state, d, actions)
        if self.carry_plan:
            if not ok.any():
                self.last["choice"] = int(np.argmax(self.last["scores"][:fresh]))
                self.previous = None
            elif self.last["choice"] < fresh:
                self.previous = scene["t"], actions[0, self.last["choice"]].numpy()
            self.last["continued"] = self.last["choice"] == fresh
        return paths, response, obs

    def solve(self, scene, preview=None):
        paths, _, _ = self.predict(scene, self.past)
        self.past.append(scene)
        answer = tracking_answer(scene, paths[self.last["choice"]])
        if self.uses_plan:
            self.last_plan = scene["t"], answer["traj"]
        return answer

    def reset_episode(self, seed):
        self.past.clear()
        self.last_plan = None
        self.previous = None
        self.last = {}

    def warm(self):
        return 0.
