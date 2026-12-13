"""Prepare a gap for a requested lane with a longitudinal speed profile.

Each row contains the result of every available action in the same traffic.
The route query (side, remaining distance) supplies the goal, never the answer.
"""
from __future__ import annotations

import argparse
import json
from contextlib import closing
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from .options import (BRAKES, HORIZON, SIGNAL_S, Ets2SimEnv, action_price, blocks, initial,
                      moving_profiles, start_states)
import contract

CUMULATIVE = ("distance_m", "follower_braking_mps", "accel_variation_mps2", "signal_idle_s",
              "collisions", "offroad_frames", "traffic_delay_s", "traffic_vehicle_s")
MEASURES = CUMULATIVE + ("start_s", "start_m", "done_s", "done_m")


def cruise_cap(speed, arm, step, duration=SIGNAL_S):
    if not arm or step >= duration:
        return None
    return max(0., speed - BRAKES[arm] * (step + 1))


def rollout(env, before, side, arm, command, duration=SIGNAL_S):
    request = side
    for step in range(HORIZON):
        limits = {}
        if request and arm and step < duration:
            if command == "accel":
                limits["accel_cap_mps2"] = -BRAKES[arm]
            else:
                limits["cruise_cap_mps"] = cruise_cap(before["speed_mps"], arm, step, duration)
        _, _, done, cut, info = env.step(request, **limits)
        after = info["metrics"]
        if done or cut:
            break
        if after["lane_changes_started"]:
            request = contract.KEEP
    scores = [after[k] - before[k] for k in CUMULATIVE]
    for event in ("last_start", "last_done"):
        if after[event + "_s"] < 0:
            scores.extend((np.inf, np.inf))
        else:
            scores.extend((after[event + "_s"] - before["time_s"], after[event + "_m"] - before["distance_m"]))
    return scores


def collect_block(task):
    seeds, path, fit_followers, delays, command, first, timed = task
    states = start_states(path)
    records = []
    settings = dict(fit_followers=1) if fit_followers else {}
    with closing(Ets2SimEnv(scenario=4, randomize=1, action_set="lane", **settings)) as env:
        for seed in seeds:
            # initial() uses the first draw of stream seed for the recorded
            # start. A separate stream avoids assigning sides by recording.
            rng = np.random.default_rng(seed if states is None else [seed, 1])
            state = initial(seed, states) if first is None else states[seed - first]
            prefix = int(rng.integers(1, HORIZON + 1)) if states is None else 1

            # The adjacent lane can appear after signalling has begun. Branch
            # from the same pending request for every arm, never from a move
            # that has already started or from an episode that has ended.
            delay = int(np.random.default_rng([seed, 2]).choice(delays))
            observed = (state or {}).get("lead_side", 0)
            side = {-1: contract.CHANGE_LEFT, 0: None, 1: contract.CHANGE_RIGHT}[observed]

            def begin():
                nonlocal side
                env.reset(seed, options=state)
                for step in range(prefix + delay):
                    obs, _, done, cut, info = env.step(contract.KEEP if step < prefix else side)
                    if done or cut or info["metrics"]["lane_changes_started"]:
                        return None, None
                    if step == prefix - 1 and side is None:
                        side = int(rng.choice(np.flatnonzero(obs[5:7]) + 1))
                return obs, info["metrics"]

            obs, before = begin()
            if obs is None:
                continue
            # Choose the durations before rolling out any of the actions.
            durations = None
            if timed:
                windows = openings(obs[None], np.array([side]), (5.2, 15.), 4.5,
                                   SIGNAL_S-delay, variable=True)
                durations = slot_durations(windows)[0]
            fixed, varied = [], []
            for arm in range(len(BRAKES)):
                if arm:
                    begin()
                outcome = rollout(env, before, side, arm, command)
                fixed.append(outcome)
                if timed:
                    duration = durations[arm]
                    if not duration:
                        outcome = fixed[0]
                    elif duration != SIGNAL_S and outcome[len(CUMULATIVE)] > min(duration, SIGNAL_S):
                        # Once the lane move starts, both rollouts release
                        # the cap. Only a different command needs a branch.
                        begin()
                        outcome = rollout(env, before, side, arm, command, duration)
                    varied.append(outcome)
            records.append((seed, prefix, obs, side, delay, fixed, varied, durations))
    return records


def collect(args):
    args.out.parent.mkdir(parents=True, exist_ok=True)
    count = args.count
    if count is None:
        if not args.starts:
            raise ValueError("provide --count or a file of --starts")
        count = len(start_states(args.starts))
    work = [(seeds, args.starts, args.fit_followers, args.signal_age, args.command,
             args.first if args.count is None else None, args.slot_out is not None)
            for seeds in blocks(args.first, count, args.jobs)]
    rows = []
    with get_context("spawn").Pool(args.jobs) as pool:
        for batch in pool.imap(collect_block, work):
            rows.extend(batch)
            print(len(rows), "matched requests", flush=True)
    seed, prefix, obs, side, delay, fixed, varied, durations = map(np.array, zip(*rows))

    def save(path, values, **extra):
        np.savez_compressed(path, seed=seed, prefix=prefix, obs=obs, side=side, signal_age=delay,
                            **extra, **dict(zip(MEASURES, values.transpose(2, 0, 1))))
        print(path, "completed", np.isfinite(values[:, :, -1]).sum(0), flush=True)

    save(args.out, fixed)
    if args.slot_out:
        args.slot_out.parent.mkdir(parents=True, exist_ok=True)
        save(args.slot_out, varied, duration_s=durations)


def clearance(obs, side, bumpers, time, travel, speed):
    """Worst signed margin to the nearer acceptable end of each target vehicle."""
    cars = obs[:, contract.OBS_VEHICLES_AT:].reshape(
        len(obs), contract.OBS_LANES, contract.OBS_SLOTS_PER_LANE, contract.OBS_SLOT)
    target = cars[np.arange(len(side)), side]
    velocity = target[:, None, :, 2] * 10. + obs[:, :1, None] * 25.
    gap = target[:, None, :, 1] * 100. + time[..., None] * velocity - travel[..., None]
    half = target[:, None, :, 3] * 10.
    closing = speed[..., None] - velocity
    front, rear = bumpers
    ahead = gap - half - front - (5. + .5 * speed[..., None] + 3. * np.maximum(0., closing))
    behind = -gap - half - rear - (5. + 3. * np.maximum(0., -closing))
    return np.where(target[:, None, :, 0] > 0, np.maximum(ahead, behind), 200.).min(2)


def merge_length(speed, width, a_max=.9, t_min=4.):
    return np.maximum(20., np.maximum(5., speed) * np.maximum(t_min, np.sqrt(5.78 * width / a_max)))


def slot_durations(windows):
    """One-second commands until the first predicted gap, with zero for no action."""
    seconds = np.where(windows[..., 3], np.ceil(windows[..., 0]), 0).astype(int)
    seconds[..., 0] = 0
    return seconds


def openings(obs, side, bumpers, width, remaining, entry_m=0., *, variable=False):
    """First reachable opening per profile on the simulator's 10 Hz decision grid.

    The fixed three-second actions coast after braking. With variable=True,
    sample preparation time together with acceleration, braking until the
    gap. Use constant traffic speed. The executor checks actual geometry
    and traffic, and ends the proposal when the manoeuvre starts.
    """
    wait = np.broadcast_to(remaining, len(obs))
    dt = np.arange(HORIZON * 10 + 1, dtype=np.float32) / 10.
    brakes = np.asarray(BRAKES, dtype=np.float32)
    estimates = []
    # Limit the temporary time x traffic arrays during offline training.
    for start in range(0, len(obs), 256):
        batch = slice(start, start+256)
        initial = obs[batch, :1] * 25.
        t = np.maximum(wait[batch, None], dt).astype(np.float32)
        grid = np.repeat(t, len(brakes), axis=1)
        braking = grid if variable else np.minimum(grid, SIGNAL_S)
        dv = braking * np.tile(brakes, len(dt))
        v = initial - dv
        distance = initial * grid - dv * (grid - .5 * braking)
        margin = clearance(obs[batch], side[batch], bumpers, grid, distance, v)
        valid = ((margin >= 0.) & (distance >= entry_m)).reshape(len(t), len(dt), -1)
        # No "first opening" for a profile the executor cannot request.
        # Otherwise braking past zero can suggest a gap reached in reverse,
        # and the shared network sees it even if this action is masked.
        if variable:
            # The last full one-second cruise cap must still allow motion.
            valid &= initial[:, :, None] - np.ceil(t[..., None]) * brakes >= .5
        else:
            valid &= moving_profiles(initial[:, 0])[:, None, :]
        first = valid.argmax(1)
        row, arm = np.arange(len(t))[:, None], np.arange(len(brakes))
        index = first * len(brakes) + arm
        begin = distance[row, index]
        # The variable-duration planner considers the shortest merge
        # plan_lane_change can execute in the remaining space.
        end = begin + (merge_length(v[row, index], width, 1.8, 2.5) if variable else
                       merge_length(v[row, index], width))
        estimates.append(np.stack((grid[row, index], begin, end, valid.any(1)), axis=2))
    return np.concatenate(estimates)


def forecast(obs, side, bumpers, width, seconds=SIGNAL_S):
    """Constant-speed traffic after a delay. An estimate, never the gap check.

    Compare the remaining distance with the quintic's nominal length on a
    straight road (LaneMerge::planned, zero heading error). The real executor
    can wait, use a shorter merge on a curved exit or veto the change.
    """
    speed = obs[:, :1] * 25.
    seconds = np.asarray(seconds, dtype=np.float32).reshape(-1, 1)
    brakes = np.asarray(BRAKES, np.float32)
    v = np.maximum(0., speed - seconds * brakes)
    # Profiles that reach zero only travel their stopping distance.
    moving_s = np.broadcast_to(seconds, v.shape).copy()
    np.divide(speed, brakes, out=moving_s, where=(v == 0.) & (brakes > 0.))
    travel = .5 * (speed + v) * moving_s
    return travel + merge_length(v, width), clearance(obs, side, bumpers, seconds, travel, v)


def inputs(obs, side, distance, representation, bumpers=(5.2, 15.), width=4.5, remaining=SIGNAL_S,
           deadline="finish", entry_m=0., windows=None):
    """Repeat state features over possible route goals, not over future traffic."""
    from .options import features
    state = features(obs, side, HORIZON, "motion", bumpers)
    length, margin = forecast(obs, side, bumpers, width)
    room = distance[:, :, None] - length[:, None, :]
    legal = moving_profiles(obs[:, 0] * 25.)
    projected = ((margin[:, None, :] >= 0.) & (room >= 0.) & legal[:, None, :]).argmax(-1)
    x = [np.repeat(state, distance.shape[1], axis=0), distance.reshape(-1, 1)/100.]
    if representation in ("gap", "phase", "reachable", "slot"):
        x.extend((np.repeat(margin, distance.shape[1], axis=0)/100., room.reshape(-1, len(BRAKES))/100.))
    if representation in ("phase", "reachable", "slot"):
        # Traffic becomes observable at different points in the signal.
        # Distinguish the first legal opportunity from the end of braking.
        wait = np.broadcast_to(remaining, len(obs))
        earliest, clearance = forecast(obs, side, bumpers, width, wait)
        signal = np.column_stack((wait/SIGNAL_S, clearance/100.))
        x.extend((np.repeat(signal, distance.shape[1], axis=0),
                  ((distance[..., None] - earliest[:, None, :])/100.).reshape(-1, len(BRAKES))))
    if representation in ("reachable", "slot"):
        if windows is None:
            windows = openings(obs, side, bumpers, width, remaining, entry_m, variable=representation == "slot")
        time, begin, end, found = windows.transpose(2, 0, 1)
        if representation == "slot":
            legal = slot_durations(windows) > 0
            legal[:, 0] = True
        at = end if deadline == "finish" or representation == "slot" else begin
        reachable = ((distance[..., None] >= at[:, None, :])
                     & (found.astype(bool) & legal)[:, None, :])
        # If no profile is predicted to work, the geometric policy keeps
        # cruise. The model can still learn an effect from observed outcomes.
        projected = reachable.argmax(-1)
        phase = np.column_stack((time / HORIZON, begin / 100., end / 100.))
        phase *= np.tile(found, (1, 3))
        x.extend((np.repeat(phase, distance.shape[1], axis=0), reachable.reshape(-1, len(BRAKES))))
    return np.column_stack(x).astype(np.float32), projected, np.repeat(legal, distance.shape[1], axis=0)


def query(data, representation, deadline="finish", trained_for=None):
    if ("duration_s" in data) != (representation == "slot"):
        raise ValueError("use --slot-out rollouts with the slot representation and fixed caps otherwise")
    # Uniform physical cutoffs on the 1 s decision grid. The same completed
    # manoeuvre can answer every query because the goal never changes the
    # simulated traffic, controls or termination of an arm.
    distance = data["obs"][:, 1:2] * 25 * np.arange(1, HORIZON+1)
    remaining = SIGNAL_S - data.get("signal_age", 0)
    x, projected, legal = inputs(data["obs"], data["side"], distance, representation,
                                 remaining=remaining, deadline=trained_for or deadline)
    safe = (data["collisions"] == 0) & (data["offroad_frames"] == 0)
    # A route turn can require initiating a move before the diverge.
    # A disappearing lane can require completing it. In either case a
    # request that never completes within the rollout is a failure.
    where = data["done_m"] if deadline == "finish" else data["start_m"]
    success = ((where[:, None, :] <= distance[..., None])
               & (safe & np.isfinite(data["done_m"]))[:, None, :])
    # An unsafe arm loses even when both miss the desired lane. The sign
    # of the difference, not the numeric spacing of these ranks, is learned.
    order = np.where(safe[:, None, :], success.astype(int), -1)
    return x, projected, success, order, legal


def dataset(paths):
    parts = []
    for path in paths:
        with np.load(path) as source:
            rows = dict(source)
            if parts and ("duration_s" in rows) != ("duration_s" in parts[0]):
                raise ValueError("cannot combine fixed and variable preparation actions in one batch")
            if "signal_age" not in rows:  # earlier data always branched before the signal
                rows["signal_age"] = np.zeros_like(rows["seed"])
            parts.append(rows)
    return {k: np.concatenate([part[k] for part in parts]) for k in parts[0]}


def action_order(projected, reference):
    """Column 0 is the reference. Other actions keep their physical order."""
    base = projected.reshape(-1)
    arms = np.broadcast_to(np.arange(len(BRAKES)), (len(base), len(BRAKES)))
    if reference == "cruise":
        return arms
    alternatives = arms[arms != base[:, None]].reshape(len(base), -1)
    return np.column_stack((base, alternatives))


def changes(arms):
    braking = np.asarray(BRAKES)[arms]
    return np.abs(braking - braking[:, :1])


def minimal_action(rank, legal, arms):
    """Only intervene if necessary, then make the smallest effective change."""
    eligible = np.where(legal, rank, -2)
    optimal = eligible == eligible.max(axis=1, keepdims=True)
    return np.where(optimal, changes(arms), np.inf).argmin(1)


def advantages(prob):
    if prob.shape[1] == 1:
        # One categorical distribution over the hindsight-optimal action.
        return prob[:, 0, 1:] - prob[:, 0, :1]
    # One distribution over loss, tie, win for each alternative.
    return prob[..., 2] - prob[..., 0]


def fit(args):
    import torch
    from .decision import network

    torch.set_num_threads(1)
    data = dataset(args.data)
    x, projected, _, order, legal = query(data, args.representation, args.deadline)
    x = torch.from_numpy(x)
    # The alternative is compared to what the reference policy would
    # actually do here. Its outcome is never part of the input.
    arms = action_order(projected, args.reference)
    rank = np.take_along_axis(order.reshape(arms.shape), arms, axis=1)
    legal = np.take_along_axis(legal, arms, axis=1)
    best_action = minimal_action(rank, legal, arms)
    if args.target == "minimum":
        # The teacher observes all rollouts. The student sees the same
        # initial state and goal as the two independent effect predictors.
        y = torch.tensor(best_action[:, None], dtype=torch.long)
    else:
        effect = np.sign(rank[:, 1:] - rank[:, :1])
        y = torch.tensor(effect + 1, dtype=torch.long)
        y[~torch.from_numpy(legal[:, 1:])] = -100  # Cross entropy's ignore_index.
    train = torch.from_numpy(np.repeat(data["seed"] % 5 != 0, HORIZON))
    ids = torch.where(train & (y >= 0).any(1))[0]
    weights, calibration = [], []
    for seed in args.seeds:
        torch.manual_seed(seed)
        model = network(x.shape[1], 3 * y.shape[1])
        opt = torch.optim.AdamW(model.parameters(), lr=.003)

        def objective(idx):
            return torch.nn.functional.cross_entropy(model(x[idx]).reshape(-1, 3), y[idx].flatten())

        best = np.inf
        for epoch in range(args.epochs):
            for idx in ids[torch.randperm(len(ids))].split(512):
                loss = objective(idx)
                opt.zero_grad(set_to_none=True)
                loss.backward()
                opt.step()
            with torch.no_grad():
                error = objective(~train).item()
                if error < best:
                    best = error
                    at = epoch+1
                    state = {k: v.clone() for k, v in model.state_dict().items()}
        print("seed", seed, "validation cross-entropy", best, "at epoch", at, flush=True)
        weights.append(state)
        model.load_state_dict(state)
        with torch.inference_mode():
            calibration.append(model(x[~train]).view(-1, y.shape[1], 3).softmax(-1))
    # Give the policy as many interventions on development data as the
    # full-information optimizer would use there. Freeze its cutoff. There is
    # no access to other traffic draws or their outcomes during deployment.
    prob = torch.stack(calibration).mean(0).numpy()
    selected = best_action[~train.numpy()]
    available = np.count_nonzero(selected)
    gains = np.where(legal[~train.numpy(), 1:], advantages(prob), -np.inf)
    # Match the smallest change from the reference that achieves a
    # strict improvement. With normal cruise this is total braking.
    cost = changes(arms[~train.numpy()])
    target = cost[np.arange(len(cost)), selected].sum()
    anchored = np.column_stack((np.zeros(len(gains)), gains))
    price = action_price(anchored, cost, target)
    print("development deviation budget", target, "price", price)
    gains = np.sort(gains.max(1))[::-1]
    cutoff = max(0., float(gains[available])) if available < len(gains) else 0.
    print("development interventions", available, "/", len(gains), "cutoff", cutoff)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(weights=weights, representation=args.representation, cutoff=cutoff, price=price,
                    deadline=args.deadline, reference=args.reference, target=args.target), args.out)
    evaluate(args.out, {k: v[data["seed"] % 5 == 0] for k, v in data.items()})


def flow_features(obs, side, bumpers, width, remaining, entry_m=0., variable=False, windows=None):
    """Current traffic and the first predicted opening, independent of the deadline."""
    from .options import features
    x = features(obs, side, HORIZON, "motion", bumpers)
    if windows is None:
        windows = openings(obs, side, bumpers, width, remaining, entry_m, variable=variable)
    t, _, _, found = windows.transpose(2, 0, 1)
    return np.column_stack((x, np.broadcast_to(remaining, len(x))/SIGNAL_S,
                            found, np.where(found, t/HORIZON, 1.))).astype(np.float32)


def fit_flow(args):
    """Estimate extra vehicle-seconds of delay against the unchanged profile."""
    import torch
    from .decision import network
    torch.set_num_threads(1)
    data = dataset(args.data)
    checkpoint = torch.load(args.model, map_location="cpu", weights_only=True)
    variable = checkpoint["representation"] == "slot"
    if variable != ("duration_s" in data):
        raise ValueError("traffic delay and the preparation policy need the same speed actions")
    x = torch.from_numpy(flow_features(data["obs"], data["side"], (5.2, 15.), 4.5,
                                       SIGNAL_S-data["signal_age"], variable=variable))
    delay = data["traffic_delay_s"]
    valid = (data["collisions"] == 0) & (data["offroad_frames"] == 0)
    # A collision truncates the outcome. It carries no evidence of saved time.
    legal = data["duration_s"] > 0 if variable else moving_profiles(data["obs"][:, 0]*25.)
    mask = torch.from_numpy(valid[:, 1:] & valid[:, :1] & legal[:, 1:])
    y = torch.tensor(delay[:, 1:]-delay[:, :1], dtype=torch.float32)
    train = torch.from_numpy(data["seed"] % 5 != 0)
    ids = torch.where(train & mask.any(1))[0]
    weights = []
    for seed in args.seeds:
        torch.manual_seed(seed)
        model = network(x.shape[1], y.shape[1])
        opt = torch.optim.AdamW(model.parameters(), lr=.003)
        best = np.inf
        for _ in range(args.epochs):
            for idx in ids[torch.randperm(len(ids))].split(128):
                loss = ((model(x[idx])-y[idx])**2)[mask[idx]].mean()
                opt.zero_grad(set_to_none=True)
                loss.backward()
                opt.step()
            with torch.no_grad():
                error = ((model(x[~train])-y[~train])**2)[mask[~train]].mean().item()
                if error < best:
                    best = error
                    state = {k: v.clone() for k, v in model.state_dict().items()}
        weights.append(state)
        print("seed", seed, "development delay MSE", best, flush=True)
    checkpoint["flow"] = weights
    args.out.parent.mkdir(parents=True, exist_ok=True)
    torch.save(checkpoint, args.out)


class Policy:
    def __init__(self, path):
        import torch
        from .decision import network
        ckpt = torch.load(path, weights_only=True, map_location="cpu")
        self.representation = ckpt["representation"]
        self.cutoff = ckpt.get("cutoff")
        self.price = ckpt.get("price")
        self.deadline = ckpt.get("deadline", "finish")
        self.reference = ckpt.get("reference", "cruise")
        self.models = []
        heads = 1 if ckpt.get("target") == "minimum" else len(BRAKES) - 1
        for state in ckpt["weights"]:
            model = network(state["0.weight"].shape[1], 3 * heads)
            model.load_state_dict(state)
            self.models.append(model.eval())
        self.flow = []
        for state in ckpt.get("flow", ()):
            model = network(state["0.weight"].shape[1], len(BRAKES)-1)
            model.load_state_dict(state)
            self.flow.append(model.eval())

    def delay(self, obs, side, bumpers, width, remaining, entry_m=0., windows=None):
        if not self.flow:
            return None
        import torch
        x = flow_features(obs, side, bumpers, width, remaining, entry_m, self.representation == "slot", windows)
        with torch.inference_mode():
            batch = torch.from_numpy(x)
            delta = torch.stack([m(batch) for m in self.flow]).mean(0).numpy()
            return np.column_stack((np.zeros(len(obs), np.float32), delta))

    def predict(self, x):
        import torch
        with torch.inference_mode():
            batch = torch.from_numpy(x)
            return torch.stack([m(batch).view(len(x), -1, 3).softmax(-1) for m in self.models]).mean(0).numpy()

    def choose(self, prob, legal, choice, projected, report=None, delay=None):
        arms = action_order(projected, self.reference)
        allowed = np.take_along_axis(legal, arms[:, 1:], axis=1)
        gain = np.where(allowed, advantages(prob), -np.inf)
        if report is not None and prob.shape[1] == 1:
            report["best_probability"] = prob[0, 0, np.argsort(arms[0])].tolist()
        elif report is not None and self.reference != "cruise":
            report.update(reference_arm=int(arms[0, 0]), effect_arms=arms[0, 1:].tolist())
        if choice == "budget":
            if self.cutoff is None:
                raise ValueError("budget mode needs a calibrated model")
            gain = gain - self.cutoff
        elif choice == "effort":
            if self.price is None:
                raise ValueError("effort mode needs a calibrated brake budget")
            gain = gain - self.price * changes(arms)[:, 1:]
        elif choice == "selective" and prob.shape[1] > 1:
            # Act only if helping is the most likely outcome.
            gain = np.where(prob.argmax(-1) == 2, gain, 0.)
        scores = np.column_stack((np.zeros(len(prob)), gain))
        if delay is not None:
            # Compare with the first reachable gap. The forecast is shared
            # across deadlines, but the geometric reference may differ.
            physical = np.repeat(delay, projected.shape[1], axis=0)
            limit = physical[np.arange(len(prob)), projected.ravel(), None]
            scores[np.take_along_axis(physical, arms, axis=1) > limit] = -np.inf
            if report is not None:
                report.update(delay_s=physical[0].tolist(), gap_arm=int(projected.flat[0]))
        pick = scores.argmax(-1)
        return arms[np.arange(len(arms)), pick]

    def action(self, obs, side, distance, bumpers, width, choice="budget", remaining=SIGNAL_S, entry_m=0.,
               report=None, windows=None):
        # Larger budgets use the farthest training query.
        d = min(distance, obs[1] * 25. * HORIZON)
        x, projected, legal = inputs(obs[None], np.array([side]), np.array([[d]]), self.representation,
                                     bumpers, width, remaining, self.deadline, entry_m, windows)
        prob = self.predict(x)
        delay = self.delay(obs[None], np.array([side]), bumpers, width, remaining, entry_m, windows)
        return int(self.choose(prob, legal, choice, projected, report, delay)[0]), prob[0]


def approaching_traffic(scene, request, obs, side):
    """Distances on the incoming leg, measured from the target lane start.

    C2 has no slots for this lane yet. Match to the local C7 graph before
    projecting, so a car on a crossing or the other fork cannot be treated
    as already beside the truck. Only the temporary model input is extended.
    """
    from . import scorer
    lanes = [lane for lane in scene["lanes"] if len(lane["pts"]) >= 2]
    target = next(i for i, lane in enumerate(lanes) if lane["id"] == request["entry_lane"])
    paths = [np.asarray(lane["pts"], dtype=float) for lane in lanes]
    segments = scorer._segments(paths)
    links = scorer.lane_successors(paths)
    lengths = [np.r_[0., np.cumsum(np.linalg.norm(np.diff(x, axis=0), axis=1))] for x in paths]
    # Include incoming roads that feed this lane. Across a downstream
    # fork stop at the end of the marked route lane.
    station = {target: request["entry_m"]}
    previous = [[] for _ in paths]
    for i, successors in enumerate(links):
        for j in successors:
            previous[j].append(i)
    pending = [target]
    while pending:
        j = pending.pop()
        for i in previous[j]:
            if i not in station and lanes[i]["rel"] in (None, request["side"]):
                station[i] = station[j] - lengths[i][-1]
                pending.append(i)
    i = target
    while True:
        j = next((k for k in links[i] if k not in station and lanes[k]["rel"] == request["side"]
                  and lanes[k]["on_route"]), None)
        if j is None:
            break
        station[j] = station[i] + lengths[i][-1]
        i = j

    cars = [[], []]
    for obj in scene["objects"]:
        match = scorer._match(segments, *obj[:3])
        if match is None or match[0] not in station:
            continue
        i, k, point, _ = match
        distance = float(station[i] + lengths[i][k] + np.linalg.norm(point - paths[i][k]))
        cars[int(distance < 0)].append((distance, obj[3], obj[4]))
    result = obs.copy()
    slots = result[contract.OBS_VEHICLES_AT:].reshape(
        contract.OBS_LANES, contract.OBS_SLOTS_PER_LANE, contract.OBS_SLOT)[side]
    per_end = len(slots) // 2
    for end, group in enumerate(cars):
        for j, (s, speed, length) in enumerate(sorted(group, key=lambda x: abs(x[0]))[:per_end]):
            # C7 box kind does not identify towing. The motion representation
            # uses the length and velocity, without the trailer indicator.
            slots[end * per_end + j] = (1., s / 100., (speed - obs[0] * 25.) / 10., length / 20., 0.)
    return result, sum(map(len, cars))


def advise(request, policy, choice, mode=None, scene=None):
    """One observation, shared by the ROS shadow and the MPPI speed proposal."""
    obs = np.asarray(request["obs"], dtype=np.float32)
    side = 1 if request["side"] < 0 else 2
    room = min(request.get("room_m", np.inf), obs[21] * 1000.)
    if obs[19] == request["side"]:
        room = min(room, obs[20] * 1500.)
    report = {"side": request["side"], "reason": request["reason"], "room_m": float(room)}
    geometry = request["bumpers"], request["width"]
    representation = policy.representation if policy else mode
    remaining = SIGNAL_S
    if representation in ("phase", "reachable", "slot"):
        remaining = request["signal_remaining_s"]
        report["signal_remaining_s"] = remaining
    entry = request.get("entry_m", 0.)
    if entry:
        obs, count = approaching_traffic(scene, request, obs, side)
        # Earliest time for cruise. openings() also requires each slower
        # profile to cover the actual distance before using a gap.
        remaining = max(remaining, entry / (obs[0] * 25.))
        report.update(entry_m=entry, incoming=count)
    windows = None
    if representation == "slot":
        windows = openings(obs[None], np.array([side]), *geometry, remaining, entry, variable=True)
    if policy:
        arm, prob = policy.action(obs, side, room, *geometry, choice=choice, remaining=remaining,
                                  entry_m=entry, report=report, windows=windows)
        if "best_probability" not in report:
            report["effects"] = prob.tolist()
    elif mode == "slot":
        # Like reachable, prefer coasting then the gentler deceleration.
        # Sample the duration too. Respect a shorter actual signal wait.
        arm = int(((windows[0, :, 2] <= room) & (windows[0, :, 3] > 0)).argmax())
    elif mode in ("projected", "reachable"):
        _, forecast, _ = inputs(obs[None], np.array([side]), np.array([[room]]),
                                "gap" if mode == "projected" else "reachable",
                                *geometry, remaining=remaining, deadline="start", entry_m=entry)
        arm = int(forecast[0, 0])
    else:
        arm = 1 if mode == "mild" else 2
        if not moving_profiles(obs[0] * 25.)[arm]:
            arm = 0
    if windows is not None:
        report["duration_s"] = int(slot_durations(windows)[0, arm])
        if windows[0, arm, 3]:
            at, begin, end = windows[0, arm, :3]
            report.update(opening_s=float(at), begin_m=float(begin), end_m=float(end))
    report.update(arm=arm, speed=float(obs[0] * 25.))
    return report


def evaluate(path, data, deadline=None):
    policy = Policy(path)
    criterion = deadline or policy.deadline
    print("model", path, "trained for", policy.deadline, "scored on", criterion)
    x, projected, success, order, legal = query(data, policy.representation, criterion, policy.deadline)
    n, queries, arms = success.shape
    prob = policy.predict(x)
    delay = policy.delay(data["obs"], data["side"], (5.2, 15.), 4.5, SIGNAL_S-data.get("signal_age", 0))
    choices = {f"cruise-{a:g}": np.where(legal[:, k], k, 0).reshape(n, queries) for k, a in enumerate(BRAKES)}
    name = policy.representation if policy.representation in ("slot", "reachable") else "projected"
    choices[name] = projected
    for name in ("net", "selective", "budget"):
        if name != "budget" or policy.cutoff is not None:
            choices[name] = policy.choose(prob, legal, name, projected, delay=delay).reshape(n, queries)
    if policy.price is not None:
        if delay is not None:
            choices["without_flow"] = policy.choose(prob, legal, "effort", projected).reshape(n, queries)
        choices["effort"] = policy.choose(prob, legal, "effort", projected, delay=delay).reshape(n, queries)
    choices["oracle"] = minimal_action(order.reshape(-1, arms), legal,
                                       action_order(projected, "cruise")).reshape(n, queries)
    base = success[:, :, 0]
    print(n, "requests, completed by 20 s", np.isfinite(data["done_s"]).sum(0),
          "contact", data["collisions"].sum(0), "off-road", data["offroad_frames"].sum(0))
    rng = np.random.default_rng(0)
    # Draw weights once for all strategies, preserving the matched traffic.
    bootstrap = rng.multinomial(n, np.full(n, 1./n), size=2000) / n
    for name, index in choices.items():
        ok = np.take_along_axis(success, index[..., None], axis=2)[..., 0]
        paired = (ok.astype(float)-base).mean(1)
        # The sampling unit is the original traffic draw, not a goal query.
        ci = np.percentile(bootstrap @ paired, [2.5, 97.5])
        result = dict(policy=name, actions=np.bincount(index.ravel(), minlength=arms).tolist(),
                      success=round(ok.mean(), 5), gain_pp=round(paired.mean()*100, 3),
                      ci_pp=(ci*100).round(3).tolist(), wins=int((ok & ~base).sum()), losses=int((~ok & base).sum()),
                      far_done=int(ok[:, -1].sum()))
        for key in CUMULATIVE:
            observed = np.take_along_axis(data[key], index, axis=1)
            if key in ("collisions", "offroad_frames"):
                result[key] = int((observed > 0).any(1).sum())
                result[key + "_queries"] = int((observed > 0).sum())
            else:
                result["delta_" + key] = round((observed - data[key][:, :1]).mean(), 4)
        print(json.dumps(result))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(required=True)
    p = modes.add_parser("collect")
    p.set_defaults(run=collect)
    p.add_argument("--first", type=int, required=True)
    p.add_argument("--count", type=int, help="number of draws (default: each recorded start once)")
    p.add_argument("--slot-out", type=Path, help="also roll out variable durations on the same traffic")
    p.add_argument("--starts", type=Path)
    p.add_argument("--command", choices=("cruise", "accel"), default="cruise",
                   help="track the speed cap with ACC or limit the requested acceleration directly")
    p.add_argument("--signal-age", type=int, nargs="+", default=[0], choices=range(SIGNAL_S + 1),
                   help="seconds of signalling already elapsed when the traffic snapshot becomes available")
    p.add_argument("--fit-followers", action="store_true",
                   help="limit initial approach speeds behind the truck using IDM")
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--out", type=Path, required=True)
    p = modes.add_parser("fit")
    p.set_defaults(run=fit)
    p.add_argument("--data", type=Path, nargs="+", required=True)
    p.add_argument("--representation", choices=("motion", "gap", "phase", "reachable", "slot"), default="gap")
    p.add_argument("--target", choices=("effects", "minimum"), default="effects",
                   help="predict each action's effect, or imitate the least change attaining the best outcome")
    p.add_argument("--reference", choices=("cruise", "projection"), default="cruise",
                   help="compare counterfactuals with unmodified cruise or the geometric proposal")
    p.add_argument("--deadline", choices=("finish", "start"), default="finish",
                   help="require completing or starting within the available distance, always finishing by 20 s")
    p.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    p.add_argument("--epochs", type=int, default=40)
    p.add_argument("--out", type=Path, required=True)
    p = modes.add_parser("fit-flow", help="add a traffic-delay model to a frozen preparation policy")
    p.set_defaults(run=fit_flow)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--data", type=Path, nargs="+", required=True)
    p.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    p.add_argument("--epochs", type=int, default=50)
    p.add_argument("--out", type=Path, required=True)
    p = modes.add_parser("evaluate")
    p.set_defaults(run=lambda args: evaluate(args.model, dataset(args.data), args.deadline))
    p.add_argument("--deadline", choices=("finish", "start"), help="evaluate all models on the same event")
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--data", type=Path, nargs="+", required=True)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
