"""Distill long-horizon lane choices from paired, closed-loop C2 rollouts.

Run from apps/learn with python -m traj.options. One second per decision.
The action is a request to the existing state machine. It can wait or refuse.
"""
from __future__ import annotations

import argparse
from contextlib import closing
import json
from multiprocessing import get_context
from pathlib import Path
import sys

import numpy as np

import contract

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "sim" / "python"))
from ets2sim import Ets2SimEnv

# A turn signal (3 s), the permitted gap wait (10 s) and time to move over.
HORIZON = 20
DRIVE_S = 120
OUTCOMES = ("distance_m", "follower_braking_mps", "accel_variation_mps2", "keep_right_s",
            "signal_idle_s", "lane_changes_started", "lane_changes_done", "collisions", "offroad_frames", "reward",
            "traffic_delay_s", "traffic_vehicle_s")


# LaneChangeRequest::update waits for a three-second signal. Use the two
# non-emergency braking actions in traj.carl as cruise-reference slopes.
SIGNAL_S = 3
BRAKES = (0., .75, 2.)


def moving_profiles(speed):
    """Exclude profiles that issue a stop command while preparing to move.

    ACC_Controller's MODE_vset_stop is 0.5 m/s. Below it HOLD ignores
    resume, even if the truck has an unobstructed lane in front of it.
    Leaving cruise alone is always an option, including from rest.
    """
    moving = np.asarray(speed)[..., None] - SIGNAL_S * np.asarray(BRAKES) >= .5
    moving[..., 0] = True
    return moving


def observed_lead(raw):
    """Map a moving C7 lead and the ego to a synthetic road. No controls or futures."""
    from . import scene
    ego = raw["ego"]
    v, limit, desired = (ego[k] or 0. for k in ("v", "speed_limit", "set_speed"))
    if min(v, limit, desired) <= 0 or len(raw["route"]) < 2 or not raw["objects"]:
        return
    objects = np.asarray(raw["objects"], dtype=float)
    rel = scene.route_relative(raw["route"], objects[:, :2], objects[:, 2])
    ahead = rel[:, 0] * scene.POS
    candidates = (ahead > 0.) & (rel[:, 4] > 0.) & (rel[:, 2] > np.cos(scene.LEAD_HEADING_RAD))
    if not candidates.any():
        return
    rear = ahead - objects[:, 4] / 2.
    i = np.where(candidates, rear, np.inf).argmin()
    lead = objects[i]
    gap = rear[i] - ego["size"]["front_m"]
    if lead[7] not in (0, 1, 2) or min(gap, lead[3], lead[4]) <= 0:
        return
    state = dict(ego_speed_kmh=v*3.6, set_speed_kmh=desired*3.6, speed_limit_kmh=limit*3.6,
                 set_speed_min_kmh=min(desired*3.6, 40.), lead_gap_m=gap,
                 lead_speed_mps=lead[3], lead_length_m=lead[4], lead_trailer=int(lead[7] == 2))
    return int(lead[8]), state


def adjacent_lead(raw, side):
    """Observed vehicle on the neighbouring lane, within its visible extent."""
    from .scene import route_project
    points = np.asarray([p for lane in raw["lanes"] if lane["rel"] == side for p in lane["pts"]])
    if len(points) < 2:
        return
    pair = observed_lead(dict(raw, route=points))
    if pair is None:
        return
    track, state = pair
    # route_project extends both ends. Don't assign a vehicle to a lane
    # by extrapolation when that lane has not opened yet or has ended.
    (s,), _, _ = route_project([[0., 0.]], points)
    center = s + raw["ego"]["size"]["front_m"] + state["lead_gap_m"] + .5 * state["lead_length_m"]
    if s < 0 or center > np.linalg.norm(np.diff(points, axis=0), axis=1).sum():
        return
    # C2 numbers lanes from the right. The random road has at least two.
    return track, dict(state, lead_side=side, ego_lane=int(side > 0))


def observed_follower(raw):
    """The vehicle currently following the truck or its trailer, not its future."""
    from .response import observations
    state = observations(raw)
    if state is not None:
        cars, lengths, gaps, _, behind = state
        candidates = np.flatnonzero(behind & (gaps >= 0) & (cars[:, 3] >= 0))
        if len(candidates):
            i = candidates[gaps[candidates].argmin()]
            return dict(follower_gap_m=float(gaps[i]), follower_speed_mps=float(cars[i, 3]),
                        follower_length_m=float(lengths[i]), follower_heavy=int(cars[i, 7] == 1))
    # Numeric scenario overrides persist across resets.
    return dict(follower_gap_m=-1.)


def recorded_starts(path, trace, adjacent=False, follower=False):
    if trace:
        from .response import sample_tick
    starts, speeds = [], {}
    with path.open(encoding="utf8") as f:
        for line in f:
            raw = json.loads(line)
            tick = sample_tick(raw) if trace else None
            if trace:
                speeds[tick] = {int(o[8]): o[3] for o in raw["objects"] if o[3] >= 0}
            for side in ((-1, 1) if adjacent else (0,)):
                pair = adjacent_lead(raw, side) if side else observed_lead(raw)
                if pair is not None:
                    if follower:
                        pair[1].update(observed_follower(raw))
                    starts.append((tick, raw["t"], *pair))
    for tick, t, track, state in starts:
        record = dict(run=path.parent.name, t=t, state=state)
        if trace:
            # Hidden traffic input. Stop at the first missing observation.
            future = []
            for step in range(1, 2 * DRIVE_S + 1):
                speed = speeds.get(tick + step, {}).get(track)
                if speed is None:
                    break
                future.append(speed)
            record["lead_trace_mps"] = future
        yield record


def starts(args):
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", encoding="utf8") as dest:
        for path in args.scenes:
            n = 0
            for record in recorded_starts(path, args.lead_trace, args.adjacent, args.follower):
                dest.write(json.dumps(record) + "\n")
                n += 1
            print(path.parent.name, n, flush=True)


def start_states(path):
    if path:
        with path.open(encoding="utf8") as f:
            rows = [json.loads(line) for line in f]
        return [dict(row["state"], lead_trace_mps=row.get("lead_trace_mps")) for row in rows]


def initial(seed, states):
    if states is not None:
        return states[np.random.default_rng(seed).integers(len(states))]


def pending(obs, mask):
    """Continue the signal through WaitGap; release it as soon as Execute starts."""
    if obs[10] or obs[11]:
        action = contract.CHANGE_LEFT if obs[15] < 0 else contract.CHANGE_RIGHT
        return action if mask[action] else contract.KEEP
    return contract.KEEP


def free_choice(obs):
    return not (obs[7] or obs[10] or obs[11] or obs[12])


def follow(env, obs, mask, continuation, policy):
    if continuation == "policy":
        return policy.choose(obs, mask)[0]
    if continuation == "mobil":
        return env.idm_mobil_action()
    return pending(obs, mask)


def outcome(before, after):
    return np.array([after[key] - before[key] for key in OUTCOMES])


def visited(env, seed, state, policy, seconds, continuation):
    """Revisit each new request and one randomly drawn opportunity to stay.

    Keep idle cruising from dominating the data. Sample before looking at
    either branch's return. A repeated request during signalling is one choice.
    """
    obs, info = env.reset(seed, options=state)
    history, changes, stays = [], [], []
    metrics, matches = [info["metrics"]], []
    for _ in range(DRIVE_S):
        mask = info["action_mask"]
        action = policy.choose(obs, mask)[0]
        if free_choice(obs) and mask[1:3].any():
            (changes if action else stays).append(len(history))
        matches.append(continuation == "policy" or action == follow(env, obs, mask, continuation, policy))
        history.append(action)
        obs, _, done, cut, info = env.step(action)
        metrics.append(info["metrics"])
        if done or cut:
            break
    if stays:
        changes.append(int(np.random.default_rng(seed).choice(stays)))

    paths = []
    for t in sorted(changes):
        # The chosen arm is already known only if every later action agrees.
        # Extend a late choice past the sampling window with the same driver.
        end = t + seconds
        known = {}
        if seconds > 0 and all(matches[t + 1:end]):
            while len(metrics) <= end and not (done or cut):
                action = follow(env, obs, info["action_mask"], continuation, policy)
                obs, _, done, cut, info = env.step(action)
                metrics.append(info["metrics"])
            known[history[t]] = outcome(metrics[t], metrics[min(end, len(metrics) - 1)])
        paths.append((history[:t], known))
    return paths


def branch(env, info, action, seconds, continuation, policy=None, brake=0.):
    before = info["metrics"]
    first = action
    for step in range(seconds):
        # The profile belongs to the initial request, never a later move.
        if step >= SIGNAL_S or action != first:
            brake = 0.
        obs, _, done, cut, info = env.step(action, accel_cap_mps2=-brake if brake else None)
        if done or cut:
            break
        # With a continuation policy KEEP now can still mean passing later.
        # The same driver controls the rest of either rollout.
        action = follow(env, obs, info["action_mask"], continuation, policy)
    return outcome(before, info["metrics"])


def collect_block(task):
    """Replay the same history for each action. The controller is stateful."""
    seeds, args = task
    seconds, path, continuation, visit = args.seconds, args.starts, args.continuation, args.visit
    states = start_states(path)
    data = []
    policy = None
    if visit:
        import torch
        torch.set_num_threads(1)
        policy = Policy(visit)
    with closing(Ets2SimEnv(scenario=4, randomize=1, action_set="lane",
                            check_lane_entries=args.check_lane_entries, fit_followers=args.fit_followers)) as env:
        for seed in seeds:
            state = initial(seed, states)
            if visit:
                paths = visited(env, seed, state, policy, seconds, continuation)
            else:
                prefix = int(np.random.default_rng(seed).integers(1, seconds + 1)) if states is None else 1
                paths = [([contract.KEEP] * prefix, {})]

            def start(history):
                obs, info = env.reset(seed, options=state)
                for request in history:
                    obs, _, done, cut, info = env.step(request)
                    if done or cut:
                        return None, None
                return obs, info

            for history, known in paths:
                obs, info = start(history)
                if obs is None:
                    continue
                actions = np.flatnonzero(info["action_mask"][:3])
                if len(actions) == 1:
                    continue
                # The recorded driver chooses a lane only. Every brake profile
                # other than zero requires its own rollout even on that lane.
                def evaluate(action, arm=0):
                    nonlocal info
                    if arm == 0 and action in known:
                        return known[action]
                    if info is None:
                        _, info = start(history)
                    result = branch(env, info, action, seconds, continuation, policy, BRAKES[arm])
                    info = None
                    return result

                base = evaluate(contract.KEEP)
                profiles = np.flatnonzero(moving_profiles(obs[0] * 25.)) if args.profiles else [0]
                for side in actions[1:]:
                    for j in profiles:
                        alt = evaluate(int(side), j)
                        data.append((seed, len(history), obs, side, base, alt, j))
    return data


def blocks(first, count, jobs):
    return np.array_split(np.arange(first, first + count), min(count, 8 * jobs))


def collect(args):
    args.out.parent.mkdir(parents=True, exist_ok=True)
    work = [(seeds, args) for seeds in blocks(args.first, args.count, args.jobs)]
    samples = []
    with get_context("spawn").Pool(args.jobs) as pool:
        for block in pool.imap(collect_block, work):
            samples.extend(block)
            print(len(samples), "paired choices", flush=True)
    seed, prefix, x, side, base, alt, arm = map(np.array, zip(*samples))
    np.savez(args.out, seed=seed, prefix=prefix, obs=x, side=side, base=base, alt=alt, outcomes=OUTCOMES,
             horizon=args.seconds, continuation=args.continuation, **({"profile": arm} if args.profiles else {}))
    print("seeds", len(np.unique(seed)), "actions", np.bincount(side),
          "changes", alt[:, OUTCOMES.index("lane_changes_done")].sum(), flush=True)


def motion(obs, side, cars, horizon, bumpers=None, brake=0.):
    """What does staying behind this leader cost? What will catch the rear?

    Integrate free travel at the synthetic truck's nominal IDM acceleration.
    For a lane occupied by a slower leader, compare that distance with what
    is left behind it at the requested time gap. The leader and follower may
    react or change lanes in the *labels*. This is only an input estimate.
    """
    v, desired, headway = obs[:, 0:1]*25., obs[:, 1:2]*25., obs[:, 2:3]*3.
    lead, rear = cars[:, :, 0], cars[:, :, contract.OBS_SLOTS_PER_LANE // 2]
    # Synthetic EgoGeometry or the live rig, measured from the C2 origin.
    front_m, back_m = (5.2, .478 + 13.6 - 1.2) if bumpers is None else bumpers
    ahead = lead[..., 1]*100. - lead[..., 3]*10. - front_m
    behind = -rear[..., 1]*100. - rear[..., 3]*10. - back_m
    lead_v = v + lead[..., 2]*10.
    rear_v = v + rear[..., 2]*10.

    def lost(t):
        rising = np.clip((desired-v)/.5, 0., t)
        free = np.minimum(v, desired)*rising + .25*rising**2 + desired*(t-rising)
        following = ahead + lead_v*t - (5. + np.minimum(desired, lead_v)*headway)
        return np.maximum(0., free-following)*lead[..., 0]

    signal, end = lost(3.), lost(horizon)
    rear_gap = behind - SIGNAL_S*(rear_v-v) - .5*brake*SIGNAL_S**2
    # The follower sees the truck at its candidate speed, not its starting speed.
    closing = rear_v - v + SIGNAL_S*brake
    target = 2. + np.maximum(0., 1.2*rear_v + rear_v*closing/(2.*np.sqrt(1.5*2.)))
    brake = np.minimum(9., 1.5*(target/np.maximum(rear_gap, .1))**2)*rear[..., 0]
    lanes = np.stack((lead[..., 0], ahead*lead[..., 0]/100., (desired-lead_v)*lead[..., 0]/10.,
                      signal/100., end/100., rear[..., 0], behind*rear[..., 0]/100.,
                      rear[..., 2], rear_gap*rear[..., 0]/100., brake/9.), axis=-1)
    return np.column_stack((side == contract.CHANGE_RIGHT, obs[:, :5], lanes.reshape(len(obs), -1),
                            (end[:, 0]-end[:, 1])/100., (brake[:, 1]-brake[:, 0])/9.)).astype(np.float32)


def features(obs, side, horizon, representation="slots", bumpers=None, profile=None):
    """Compare current and target lane slots, sharing the model across sides.

    The truck may catch a lead before the end of the option. The follower may
    catch the trailer during the signal. Supply these relative displacements
    alongside the measured distances, without assuming constant speed labels.
    """
    slots = obs[:, contract.OBS_VEHICLES_AT:].reshape(
        len(obs), contract.OBS_LANES, contract.OBS_SLOTS_PER_LANE, contract.OBS_SLOT)
    target = slots[np.arange(len(obs)), side]
    cars = np.stack((slots[:, 0], target), axis=1)
    if profile is not None:
        brake = np.asarray(BRAKES, dtype=np.float32)[profile, None]
        # Observed state, plus the rear reaction projected for this option.
        x = motion(obs, side, cars, horizon, bumpers, brake)
        return np.column_stack((x, brake))
    if representation == "motion":
        return motion(obs, side, cars, horizon, bumpers)
    relative = cars[..., 2] * 10.
    gap = cars[..., 1] * 100.
    # Following the current lead, and reaching cruise speed on a free lane.
    cruise = relative + 25. * (obs[:, 0] - obs[:, 1])[:, None, None]
    projected = np.stack(((gap + 3. * relative) / 100.,
                          (gap + horizon * cruise) * cars[..., 0] / 100.), axis=-1)
    x = np.concatenate((cars, projected), axis=-1)
    return np.column_stack((side == contract.CHANGE_RIGHT, obs[:, :5], obs[:, 24:28],
                            x.reshape(len(obs), -1))).astype(np.float32)


def follower_time(obs):
    """Approximate the distance lost in one headway in reference-speed seconds."""
    reference = 25. * np.where(obs[:, 17] > 0, obs[:, 17], obs[:, 18])
    return np.divide(3. * obs[:, 2], reference, out=np.zeros_like(reference), where=reference > 0)


def variation_price(groups, side, benefit, variation):
    """Lagrange price for no net predicted increase over KEEP on these decisions.

    KEEP and the available sides compete at each state. As the price rises
    the selected total variation cannot increase. This constrains the fitted
    model on these states, not the realized cost of a closed-loop episode.
    """
    _, index = np.unique(groups, axis=0, return_inverse=True)
    index = index.reshape(-1)
    gain = np.full((index.max() + 1, int(side.max()) + 1), -np.inf)
    gain[:, 0] = 0.
    cost = np.zeros_like(gain)
    gain[index, side], cost[index, side] = benefit, variation
    return action_price(gain, cost, 0.)


def action_price(gain, cost, budget):
    """Lowest price yielding total cost within budget. Action zero has zero cost."""
    rows = np.arange(len(gain))

    def total(price):
        return cost[rows, (gain - price * cost).argmax(1)].sum()

    if total(0.) <= budget:
        return 0.
    # At the upper bound every cost-increasing choice loses to KEEP.
    high = 1.
    while total(high) > budget:
        high *= 2.
    low = 0.
    while not np.isclose(low, high, rtol=np.finfo(np.float32).eps, atol=0.):
        mid = (low + high) / 2
        if total(mid) > budget:
            low = mid
        else:
            high = mid
    return high


def two_hot(values, train):
    """Project each observed effect onto two neighbouring values (DreamerV3).

    Outcomes are in physical units. Spend more of the 51 bins near zero,
    but retain the range of the training impacts, including terminal losses.
    """
    import torch
    limit = values[train].abs().amax(0).clamp_min(1.)
    z = torch.arange(-25, 26) / 25
    support = z.sign() * torch.expm1(z.abs() * torch.log1p(limit[:, None]))
    v = values.T.contiguous()
    right = torch.searchsorted(support, v).clamp(1, support.shape[1] - 1)
    low = support.gather(1, right - 1)
    weight = ((v - low) / (support.gather(1, right) - low)).clamp(0., 1.)
    labels = values.new_zeros((*values.shape, support.shape[1]))
    labels.scatter_(2, (right - 1).T[..., None], (1 - weight).T[..., None])
    labels.scatter_(2, right.T[..., None], weight.T[..., None])
    return support, labels


def aggregate(predictions, center, scale, support):
    import torch
    scores = torch.stack(predictions)
    if support is not None:
        probabilities = scores.unflatten(-1, support.shape).softmax(-1)
        return (probabilities.mean(0) * support).sum(-1)
    return center + scale * scores.mean(0)


def grouped_candidates(parts):
    """Each decision has KEEP and all rollouts from one prefix of one drive."""
    import torch
    groups = {}
    offset = 0
    for source, part in enumerate(parts):
        for seed, prefix in zip(part["seed"], part["prefix"]):
            groups.setdefault((source, seed, prefix), []).append(offset)
            offset += 1
    # Pad with a duplicate choice. The maximum over alternatives is unchanged.
    width = max(map(len, groups.values()))
    return torch.tensor([row + [row[-1]] * (width-len(row)) for row in groups.values()])


def spo_loss(predicted, realized):
    """SPO+ for maximizing one of the paired gains, including KEEP at zero."""
    import torch
    keep = torch.zeros_like(realized[:, :1])
    truth = torch.cat((keep, realized), dim=1)
    score = torch.cat((keep, predicted), dim=1)
    # max(2s - y) - (2s - y)[argmax y]. Each objective has its own best arm.
    adjusted = 2 * score - truth
    teacher = truth.argmax(dim=1, keepdim=True)
    return (adjusted.max(dim=1, keepdim=True).values - adjusted.gather(1, teacher)).mean()


def fit(args):
    import torch
    from .decision import network
    torch.set_num_threads(1)
    parts = [np.load(path) for path in [args.data, *args.augment]]
    horizon, = {int(p["horizon"]) for p in parts}
    obs, side = (np.concatenate([p[k] for p in parts]) for k in ("obs", "side"))
    profile = None
    if any("profile" in p for p in parts):
        if args.representation != "motion":
            raise ValueError("speed profiles need relative motion features")
        profile = np.concatenate([p["profile"] if "profile" in p else np.zeros(len(p["side"]), int) for p in parts])
    x = torch.from_numpy(features(obs, side, horizon, args.representation, profile=profile))
    # Estimate the differences, including failures. Both outcomes start from
    # exactly the same traffic state, so small gains are directly supervised.
    measured = args.traffic_cost == "delay"
    targets = ("reward", "distance_m", "traffic_delay_s" if measured else "follower_braking_mps",
               "accel_variation_mps2")
    # Project each collection onto the requested metrics. Earlier braking
    # rollouts did not yet record delay or the number of vehicle-seconds.
    differences = []
    for part in parts:
        columns = part["outcomes"].tolist()
        base, alt = part["base"], part["alt"]
        delta = alt - base
        effect = delta[:, [columns.index(k) for k in targets]]
        if measured:
            # A collision truncates the traffic observation. Do not award the
            # shorter rollout a delay saving. Its terminal penalty remains.
            terminal = [columns.index(k) for k in ("collisions", "offroad_frames")]
            effect[(alt[:, terminal] + base[:, terminal]).any(1), 2] = 0.
        # Scenario::keep_right_cost only applies on keep_right_road.
        no_keep_right = effect[:, 0] + .15 * delta[:, columns.index("keep_right_s")]
        differences.append(np.column_stack((effect, no_keep_right)))
    y = torch.tensor(np.concatenate(differences), dtype=torch.float32)
    targets += ("reward_without_keep_right",)
    # Keep the validation states identical across input and training-data
    # comparisons. Repeated starts from a training delivery are training only.
    train = torch.ones(len(obs), dtype=torch.bool)
    train[:len(parts[0]["seed"])] = torch.from_numpy(parts[0]["seed"] % 5 != 0)
    features_by_decision, training = x, train
    support = None
    preference = args.criterion in ("regret", "spo")
    if preference:
        # Score gains relative to KEEP. Regret compares each pair, SPO+
        # compares all feasible actions from the same decision at once.
        cost = y[:, 2] if measured else y[:, 2] * torch.from_numpy(follower_time(obs))
        y = torch.stack((y[:, 0], y[:, 0] - cost, y[:, 4], y[:, 4] - cost), dim=1)
        targets = ("native", "shared", "native_without_keep_right", "shared_without_keep_right")
        center, scale = torch.zeros(y.shape[1]), torch.ones(y.shape[1])
        if args.criterion == "spo":
            group = grouped_candidates(parts)
            features_by_decision, training = x[group], train[group[:, 0]]
            labels = y

            def objective(prediction, idx):
                return spo_loss(prediction, y[group[idx]])
        else:
            weight = y.abs() / y[train].abs().mean(0).clamp_min(1.e-6)
            labels = (y > 0).float()

            def objective(prediction, idx):
                return torch.nn.functional.binary_cross_entropy_with_logits(prediction, labels[idx], weight=weight[idx])
    elif args.criterion == "twohot":
        center, scale = y[train].mean(0), torch.ones(y.shape[1])
        support, labels = two_hot(y, train)

        def objective(prediction, idx):
            log_probs = prediction.unflatten(-1, support.shape).log_softmax(-1)
            return -(labels[idx] * log_probs).sum(-1).mean()
    else:
        center = y[train].mean(0)
        scale = y[train].std(0).clamp_min(1.e-6)
        labels = (y - center) / scale

        def objective(prediction, idx):
            return torch.nn.functional.mse_loss(prediction, labels[idx])
    ids = training.nonzero().flatten()
    weights = []
    for seed in args.seeds:
        torch.manual_seed(seed)
        model = network(x.shape[1], labels[0].numel())
        opt = torch.optim.AdamW(model.parameters(), lr=.003)
        best = float("inf")
        for _ in range(args.epochs):
            for idx in ids[torch.randperm(len(ids))].split(128):
                loss = objective(model(features_by_decision[idx]), idx)
                opt.zero_grad(set_to_none=True)
                loss.backward()
                opt.step()
            with torch.no_grad():
                error = objective(model(features_by_decision[~training]), ~training).item()
                if error < best:
                    best = error
                    state = {k: v.clone() for k, v in model.state_dict().items()}
        weights.append(state)
    with torch.inference_mode():
        outputs = []
        for state in weights:
            model.load_state_dict(state)
            outputs.append(model(x))
        prediction = aggregate(outputs, center, scale, support).numpy()
    price = 0.
    if args.balance_variation:
        groups = np.concatenate([np.column_stack((np.full(len(p["seed"]), i), p["seed"], p["prefix"]))
                                 for i, p in enumerate(parts)])
        traffic = prediction[:, 2] if measured else prediction[:, 2] * follower_time(obs)
        use = train.numpy()
        actions = side if profile is None else 1 + (side - 1)*len(BRAKES) + profile
        price = variation_price(groups[use], actions[use], (prediction[:, 0] - traffic)[use], prediction[use, 3])
        print("price per added m/s² of acceleration variation", price)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(weights=weights, center=center, scale=scale, horizon=horizon, support=support, variation_price=price,
                    representation=args.representation, criterion=args.criterion, traffic_cost=args.traffic_cost,
                    profiles=profile is not None), args.out)
    pred = prediction[~train.numpy()]
    truth = y[~train].numpy()
    print("train, validation pairs", int(train.sum()), len(truth), "columns", targets)
    if args.criterion == "spo":
        choices = group[~training].numpy()
        zeros = np.zeros((len(choices), 1, y.shape[1]))
        values = np.concatenate((zeros, y.numpy()[choices]), axis=1)
        score = np.concatenate((zeros, prediction[choices]), axis=1)
        loss = values.max(1) - np.take_along_axis(values, score.argmax(1)[:, None], axis=1)[:, 0]
        print("missed value vs. keep", values.max(1).sum(0))
        print("missed value learned", loss.sum(0))
    elif args.criterion == "regret":
        print("missed value vs. keep", np.maximum(truth, 0).sum(0))
        print("missed value learned", np.where((pred > 0) != (truth > 0), np.abs(truth), 0).sum(0))
    else:
        print("MAE at training mean", np.abs(truth - center.numpy()).mean(0))
        print("MAE learned", np.abs(truth - pred).mean(0))
    print("positive predicted, observed", (pred[:, 0] > 0).sum(), (truth[:, 0] > 0).sum())


class Policy:
    """One policy for the synthetic highway and the map-based city simulator."""
    def __init__(self, path, objective="shared"):
        import torch
        from .decision import network
        self.objective = objective
        data = torch.load(path, weights_only=True, map_location="cpu")
        self.horizon = data["horizon"]
        self.representation = data.get("representation", "slots")
        self.profiles = data.get("profiles", False)
        self.classifier = data.get("criterion") in ("regret", "spo")
        self.support = data.get("support")
        self.traffic_cost = data.get("traffic_cost", "braking")
        self.variation_price = data.get("variation_price", 0.)
        self.models = []
        for state in data["weights"]:
            width = self.support.numel() if self.support is not None else len(data["center"])
            model = network(state["0.weight"].shape[1], width)
            model.load_state_dict(state)
            self.models.append(model.eval())
        self.center, self.scale = data["center"], data["scale"]

    def warm(self):
        """Prepare both CPU batch sizes before the live planner starts ticking."""
        obs = np.zeros(contract.OBS_SIZE, dtype=np.float32)
        self.choose(obs, np.array([True, True, False]))
        self.choose(obs, np.array([True, True, True]))

    def predict(self, obs, actions, bumpers=None, profile=None):
        import torch
        if self.profiles and profile is None:
            profile = np.zeros(len(actions), int)
        with torch.inference_mode():
            x = torch.from_numpy(features(obs, actions, self.horizon, self.representation, bumpers, profile))
            return aggregate([m(x) for m in self.models], self.center, self.scale, self.support).numpy()

    def choose(self, obs, mask, own=True, keep_right=True, bumpers=None):
        # A lane-only executor can only ask for actions without speed preparation.
        return self.propose(obs, mask, own, keep_right, bumpers, speed=False)[:2]

    def propose(self, obs, mask, own=True, keep_right=True, bumpers=None, speed=True):
        """Compare KEEP with each executable (direction, speed profile)."""
        if self.objective == "keep":
            return contract.KEEP, {}, 0
        if obs[10] or obs[11]:
            return (pending(obs, mask) if own else contract.KEEP), {}, 0
        if not free_choice(obs):
            return contract.KEEP, {}, 0
        candidates = np.flatnonzero(mask[1:3]) + 1
        if not len(candidates):
            return contract.KEEP, {}, 0
        profile = None
        if self.profiles:
            choices = np.flatnonzero(moving_profiles(obs[0]*25.)) if speed else [0]
            profile = np.tile(choices, len(candidates))
            candidates = np.repeat(candidates, len(choices))
        pred = self.predict(np.repeat(obs[None], len(candidates), axis=0), candidates, bumpers, profile)
        if self.classifier:
            advantage = pred[:, (0 if keep_right else 2) + int(self.objective == "shared")]
        else:
            advantage = pred[:, 0 if keep_right or pred.shape[1] == 4 else 4].copy()
            if self.objective == "shared":
                advantage -= pred[:, 2] if self.traffic_cost == "delay" else pred[:, 2] * follower_time(obs[None])[0]
                advantage -= self.variation_price * pred[:, 3]
        best = int(advantage.argmax())
        action = int(candidates[best]) if advantage[best] > 0 else contract.KEEP
        # Preserve one set of effects per side for the existing log consumer.
        effects = {}
        by_side = {}
        for i, k in enumerate(candidates):
            if int(k) not in by_side or advantage[i] > by_side[int(k)]:
                by_side[int(k)] = advantage[i]
                effects[int(k)] = pred[i].tolist()
        arm = int(profile[best]) if action and profile is not None else 0
        return action, effects, arm


# Keep the learned choice of when to pass separate from the choice of when
# to return. These ablations use the same checkpoint and the same traffic.
LEARNED = ("native", "shared", "no_right_cost", "mobil_return", "joint")


def drive_block(task):
    seeds, args = task
    states = start_states(args.starts)
    rows = []
    policy = None
    for name in args.policies:
        learned = name in LEARNED
        if learned:
            if policy is None:
                import torch
                torch.set_num_threads(1)
                policy = Policy(args.weights)
                if "joint" in args.policies and not policy.profiles:
                    raise ValueError("joint needs weights trained on speed profiles")
            policy.objective = "native" if name == "native" else "shared"
        driver = name if name in ("behavior_tree", "idm_mobil") else "external"
        settings = {"check_lane_entries": 1} if args.check_lane_entries else {}
        if args.fit_followers:
            settings["fit_followers"] = 1
        if args.traffic_headway_scale != 1.:
            settings["traffic_headway_scale"] = args.traffic_headway_scale
        with closing(Ets2SimEnv(driver, scenario=args.scenario, randomize=int(args.randomize),
                                action_set="lane", episode_s=args.seconds, **settings)) as env:
            for seed in seeds:
                obs, info = env.reset(seed, options=initial(seed, states))
                requests = np.zeros(len(BRAKES), int)
                held_side = remaining = 0
                brake = 0.
                while True:
                    action = contract.KEEP
                    if learned:
                        action, effects, arm = policy.propose(
                            obs, info["action_mask"], keep_right=name in ("native", "shared", "joint"),
                            speed=name == "joint")
                        if effects and action:
                            requests[arm] += 1
                            held_side, remaining, brake = action, SIGNAL_S, BRAKES[arm]
                        if (name == "mobil_return" and action == contract.KEEP and free_choice(obs)
                                and env.idm_mobil_action() == contract.CHANGE_RIGHT):
                            action = contract.CHANGE_RIGHT
                    if action != held_side:
                        remaining = 0
                    cap = -brake if remaining > 0 and brake else None
                    obs, _, done, cut, info = env.step(action, accel_cap_mps2=cap)
                    remaining -= 1
                    if done or cut:
                        break
                metrics = info["metrics"]
                if name == "joint":
                    metrics["profile_requests"] = requests.tolist()
                if not np.isfinite(metrics["min_ttc_s"]):
                    metrics["min_ttc_s"] = None
                rows.append(dict(policy=name, seed=int(seed), scenario=args.scenario,
                                 randomized=args.randomize, check_lane_entries=args.check_lane_entries,
                                 fit_followers=args.fit_followers, traffic_headway_scale=args.traffic_headway_scale,
                                 **metrics))
    return rows


def drive(args):
    args.out.parent.mkdir(parents=True, exist_ok=True)
    work = [(seeds, args) for seeds in blocks(args.first, args.count, args.jobs)]
    with args.out.open("w", encoding="utf8") as stream, get_context("spawn").Pool(args.jobs) as pool:
        for rows in pool.imap(drive_block, work):
            for row in rows:
                stream.write(json.dumps(row, allow_nan=False) + "\n")
            stream.flush()
            print("through seed", rows[-1]["seed"], flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(required=True)
    recorded = sub.add_parser("starts")
    recorded.set_defaults(func=starts)
    recorded.add_argument("scenes", nargs="+", type=Path)
    recorded.add_argument("--lead-trace", action="store_true",
                          help="supply the simulator with the same lead's subsequent C7 speed samples")
    recorded.add_argument("--follower", action="store_true",
                          help="also place the immediate observed follower at reset, reacting to the new ego motion")
    recorded.add_argument("--adjacent", action="store_true",
                          help="replay the nearest observed lead on the requested neighbouring lane")
    recorded.add_argument("--out", required=True, type=Path)
    generate = sub.add_parser("collect")
    generate.add_argument("--seconds", type=int, default=HORIZON)
    generate.add_argument("--visit", type=Path, help="collect at decision points reached by this policy over 120 s")
    generate.add_argument("--continuation", choices=("keep", "mobil", "policy"), default="keep",
                          help="after one decision both arms hold their lane, follow MOBIL, or use the --visit policy")
    generate.add_argument("--profiles", action="store_true",
                          help="roll out each lane request with nominal, mild and firm speed preparation")
    generate.set_defaults(func=collect)
    test = sub.add_parser("drive")
    test.set_defaults(func=drive)
    test.add_argument("--weights", type=Path)
    names = ("keep", "behavior_tree", "idm_mobil", *LEARNED)
    test.add_argument("--policies", nargs="+", choices=names, default=names[:5])
    test.add_argument("--scenario", type=int, default=4)
    test.add_argument("--randomize", action="store_true")
    test.add_argument("--traffic-headway-scale", type=float, default=1.,
                      help="scale other drivers' IDM time gaps after drawing the same initial traffic")
    test.add_argument("--seconds", type=int, default=DRIVE_S)
    for p in (generate, test):
        p.add_argument("--fit-followers", action="store_true",
                       help="limit initial approach speeds behind the truck using IDM")
        p.add_argument("--check-lane-entries", action="store_true",
                       help="predict simultaneous entries before requesting or continuing a lane change")
        p.add_argument("--first", type=int, required=True)
        p.add_argument("--count", type=int, required=True)
        p.add_argument("--jobs", type=int, default=1)
        p.add_argument("--starts", type=Path, help="draw observed following states from this JSONL")
        p.add_argument("--out", type=Path, required=True)
    train = sub.add_parser("fit")
    train.set_defaults(func=fit)
    train.add_argument("--data", type=Path, required=True)
    train.add_argument("--augment", nargs="+", type=Path, default=[])
    train.add_argument("--representation", choices=("slots", "motion"), default="slots")
    train.add_argument("--criterion", choices=("effects", "twohot", "regret", "spo"), default="effects",
                       help="estimate mean effects, distributions, binary regret or joint SPO+ regret")
    train.add_argument("--traffic-cost", choices=("braking", "delay"), default="braking",
                       help="projected follower loss or paired travel delay of the initial vehicles")
    train.add_argument("--balance-variation", action="store_true",
                       help="price total acceleration variation against KEEP on training states in shared mode")
    train.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    train.add_argument("--epochs", type=int, default=50)
    train.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if args.func == collect and args.continuation == "policy" and not args.visit:
        ap.error("--continuation policy needs a --visit driver")
    if args.func == fit and args.balance_variation and args.criterion in ("regret", "spo"):
        ap.error("--balance-variation needs predicted effects")
    if args.func == drive and not args.weights and set(LEARNED).intersection(args.policies):
        ap.error("learned policies require --weights")
    args.func(args)


if __name__ == "__main__":
    main()
