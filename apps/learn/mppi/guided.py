"""Optional tactical policy for the closed-loop simulator. The default MPPI is untouched."""
from __future__ import annotations

import time

import numpy as np
import torch

from traj import actions, decision
from . import planner


class Guided(planner.RoadMppi):
    """Turn an offline preference into a side request and a motion reference.
    The ordinary optimizer retains its bands, stops, speed limits, jerk and collision
    costs. Compare a reference for the acceleration cost to a speed profile.
    """
    def __init__(self, weights, reference="accel", mode="direct", lateral=True, **kwargs):
        super().__init__(**kwargs)
        self.reference = reference
        self.lateral = lateral
        self.mode = mode
        self.models = [] if weights == ["current"] else [decision.load(path) for path in weights]
        self.relative = any(m.relative for m in self.models)
        if self.relative and not all(m.relative for m in self.models):
            raise ValueError("ensemble checkpoints require a common observation")
        if mode == "traffic" and (not self.models or any(m[-1].out_features != 3 for m in self.models)):
            raise ValueError("--decision-mode traffic needs --effects checkpoints")
        self.active = False
        self.clear_choice()

    def reset_episode(self, seed):
        super().reset_episode(seed)
        self.clear_choice()

    def clear_choice(self):
        self.target = None
        self.options = {}
        self.decision = None
        self.next_at = None

    def warm(self):
        elapsed = super().warm()
        self.active = True
        return elapsed

    def choose(self, scene):
        choice = actions.observe(scene, relative=self.relative)
        if choice is None:
            return {}
        live = choice.live
        rank = (decision.rank(self.models, choice.obs, live, traffic=self.mode == "traffic")
                if self.models else decision.value(live))
        valid = live[:, decision.RULE] == 0
        if self.mode == "direct" and not self.models:
            valid = decision.feasible(live)
        if not self.lateral:
            valid &= choice.actions[:, 0] == 0
        # The route and the executor can change between policy calls. Compute
        # the lexicographic winner per lane before route filtering, then the
        # winner across enabled lanes. This also handles an off-route clear lane.
        options = {}
        for side in np.unique(choice.actions[valid, 0]):
            lane = valid & (choice.actions[:, 0] == side)
            clear = lane & (live[:, decision.HIT] == 0)
            preferred = self.mode != "direct" and clear.any()
            k = np.argmax(np.where(clear if preferred else lane, rank, -np.inf))
            v = np.r_[scene["ego"]["v"], choice.paths[k, :, 3]]
            options[int(side)] = ((preferred, float(rank[k])), v)
        return options

    def branches(self, scene, w):
        if self.active:
            self.select(scene, w)
        return super().branches(scene, w)

    def select(self, scene, w):
        start = time.perf_counter()
        t = scene["t"]
        ms = None
        if self.next_at is None or t >= self.next_at - 1e-6 or t < self.next_at - actions.GRID.step:
            self.options = self.choose(scene)
            self.next_at = t + actions.GRID.step
            ms = round(1000 * (time.perf_counter() - start), 3)
        # A preferred lane cannot override navigation. Reuse the same route
        # geometry as the trajectory planner, then let the executor check gaps.
        allowed = {0}
        lc = scene["ego"].get("lane_change") or {}
        if not w["want"] and lc.get("state", "none") == "none" and any(self.options):
            st, pf = w["st"], w["pf"]
            leaves = planner.route_leaves(pf.s, st.own_on, st.left_on, st.right_on,
                                           scene["ego"]["v"], pf.length_given)
            allowed.update(side for side, name in ((-1, "left"), (1, "right")) if not leaves[name])
        lane = max((side for side in (0, -1, 1) if side in allowed and side in self.options),
                   key=lambda side: self.options[side][0], default=0)
        self.target = None
        self.decision = {"ms": ms, "request": lane, "accel": None}
        if lane in self.options:
            _, speeds = self.options[lane]
            acceleration = np.diff(speeds) / actions.GRID.step
            age = t - (self.next_at - actions.GRID.step)
            times = age + (np.arange(self.cfg.horizon) + 1.) * self.cfg.dt
            if self.reference == "speed":
                at = np.arange(len(speeds)) * actions.GRID.step
                ref = np.interp(times, at, speeds, right=np.inf)
            else:
                steps = ((times - .5 * self.cfg.dt) / actions.GRID.step).astype(int)
                ref = np.r_[acceleration, 0.][np.minimum(steps, len(acceleration))]
            self.target = torch.as_tensor(ref, dtype=torch.float32, device=self.device)
            self.decision["accel"] = round(float(acceleration[0]), 3)

    def solve(self, scene, preview=None):
        result = super().solve(scene, preview)
        if self.active:
            if not result["lever"]:
                result["lever"] = self.decision["request"]
            self.last["decision"] = self.decision
        return result

    def costs(self, w, scene, states, speed, acc, delta, u, branch_of, branches, ci=None):
        if self.reference == "speed":
            if ci is None:
                ci = self.cost_inputs(w, branches, branch_of.cpu().numpy())
            # Include warm-up in the same compiled path as actual decisions.
            ci["policy_speed"] = self.target if self.target is not None else torch.full_like(ci["times"], torch.inf)
        total, terms, band = super().costs(w, scene, states, speed, acc, delta, u, branch_of, branches, ci)
        if self.reference == "accel" and self.target is not None:
            # w_accel * ((a - reference)^2 - a^2), in both eager and fused planners.
            change = self.cfg.w_accel * ((self.target - 2 * acc) * self.target).sum(1)
            terms["comfort"] = terms["comfort"] + change
            total = total + change
        return total, terms, band


class PrepareProvider(planner.SeedProvider):
    """Propose reaching the selected speed on every branch. The optimizer
    can still retain the nominal or ordinary geometric proposal instead.
    """
    label = "prepare"
    steps = 0
    speed = 0.

    def provide(self, ctx):
        if not self.steps:
            return []
        cfg = ctx["cfg"]
        slope = (self.speed - ctx["scene"]["ego"]["v"]) / (self.steps * cfg.dt)
        if slope >= 0:
            return []
        seeds = ctx["seeds"].copy()
        seeds[:, :self.steps, 1] = np.minimum(seeds[:, :self.steps, 1], max(cfg.accel_min, slope))
        return [planner.Proposal(u, i) for i, u in enumerate(seeds)]


class PrepareSpeed(planner.RoadMppi):
    """Follow a single profile for a pending request. Never change the lever."""

    def __init__(self, weights, choice, **kwargs):
        super().__init__(**kwargs)
        from traj import prepare
        self.proposal = PrepareProvider()
        self.providers.append(self.proposal)
        self.mode = weights
        self.policy = None if weights in ("mild", "firm", "projected", "reachable", "slot") else prepare.Policy(weights)
        self.choice = choice
        self.active = False
        self.clear_request()

    def reset_episode(self, seed):
        super().reset_episode(seed)
        self.clear_request()

    def clear_request(self):
        self.voluntary = None
        self.onset = None
        self.target = None
        self.proposal.steps = 0
        self.proposal.speed = 0.

    def warm(self):
        # A no-op must use the identical cost graph as the reference run.
        # Compile both variants without making decisions in the warm scenes.
        self.active = False
        self.target = None
        elapsed = super().warm()
        self.target = torch.full((self.cfg.horizon,), torch.inf, dtype=torch.float32, device=self.device)
        elapsed += super().warm()
        self.target = None
        self.active = True
        return elapsed

    def select(self, scene):
        from traj import prepare
        request = scene["preparation"]
        self.proposal.steps = 0
        self.target = None
        report = None
        if request["side"]:
            self.voluntary = None
            if "obs" in request:
                report = prepare.advise(request, self.policy, self.choice, self.mode, scene)
                self.onset = (scene["t"], report["speed"], report["arm"],
                              report.get("duration_s", prepare.SIGNAL_S))
        else:
            self.onset = None
            # The lane executor consumes the decision on the next tick. Do
            # not transfer braking to a rejected, superseded or finished move.
            if self.voluntary:
                side, start, speed, arm = self.voluntary
                if request.get("policy_side") == side:
                    self.onset = start, speed, arm, prepare.SIGNAL_S
                else:
                    self.voluntary = None
        if self.onset:
            start, speed, arm, duration = self.onset
            age = scene["t"] - start
            if arm and 0 <= age < duration:
                # Match C2's one-second caps. After expiry or when
                # execution starts, only the original MPPI costs remain.
                times = age + (np.arange(self.cfg.horizon) + 1) * self.cfg.dt
                step = np.ceil(times - 1e-6)
                cap = np.where(step <= duration, np.maximum(0., speed - prepare.BRAKES[arm]*step), np.inf)
                self.proposal.steps = int(np.isfinite(cap).sum())
                # For a gap beyond the MPPI horizon, seed only the part
                # of the deceleration visible in this planning cycle.
                self.proposal.speed = max(0., speed - prepare.BRAKES[arm] * min(duration, times[-1]))
                self.target = torch.as_tensor(cap, dtype=torch.float32, device=self.device)
        return report

    def solve(self, scene, preview=None):
        report = self.select(scene) if self.active else None
        result = super().solve(scene, preview)
        if report is not None:
            self.last["preparation"] = report
        return result

    def cost_inputs(self, w, branches, bo):
        ci = super().cost_inputs(w, branches, bo)
        if self.target is not None:
            ci["policy_speed"] = self.target
        return ci
