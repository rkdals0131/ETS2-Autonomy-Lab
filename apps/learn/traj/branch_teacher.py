"""CEM proposal search and distance-indexed verification on live CityVec snapshots."""
import json
import math
from types import SimpleNamespace
import numpy as np
import torch
from torch.nn import functional as F

from . import motion_model, policy_model
from .branching import DistancePlan, follow
from .observation import views
from sim_world import road


INTENTS = ("cruise",)*6 + ("follow",)*4 + ("left",)*2 + ("right",)*2 + ("yield",)*2


def traffic_features(o, paths, controls):
    """A constant-velocity occupancy per observed actor, independent of the student."""
    agents = o["agents"][:, :, -1]
    ids = torch.arange(agents.size(1), device=agents.device)[None]
    times = torch.arange(1, motion_model.T+1, device=agents.device)*.5
    velocity = agents[..., 2:4]*agents[..., 4:5]
    xy = agents[..., None, :2] + velocity[..., None, :]*times[:, None]
    motion = torch.cat((xy, velocity[..., None, :].expand_as(xy)), -1)
    future = motion[:, None, :, None].expand(-1, paths.size(1)+1, -1, -1, -1, -1)
    world = future, future.new_zeros(future.shape[:4]), agents[..., 6].bool()
    return motion_model.physics(o, paths, controls, ids, world)


def route_seeds(obs, exit_side=0):
    """Offline pursuit over the packed metre grid, including curve caps and stop lines."""
    c = obs["corridor"].astype(np.float64)
    s = c[:, 4]
    pf = SimpleNamespace(s=s, xy=c[:, :2], heading=np.arctan2(c[:, 3], c[:, 2]))
    v, acc, steer = obs["ego_hist"][-1, [3, 4, 6]].astype(float)
    cfg = motion_model.CFG
    args = cfg, motion_model.RIG, pf, v, acc, steer
    offsets = np.array([0., .12, -.12, 0., .22, -.22, 0., .1, -.1, 0., .48, .85, -.48, -.85, 0., 0.])
    ramp = np.clip(s/max(16., 3*v), 0., 1.)
    targets = offsets[:, None]*(ramp*ramp*(3-2*ramp))
    for slot, column in ((11, 8), (13, 9)):
        if c[30, column]:
            targets[slot] = c[:, column]*ramp*ramp*(3-2*ramp)
    if exit_side:
        # Spread the adjacent-lane approach over distinct transition durations.
        adjacent = c[:, 8 if exit_side < 0 else 9]
        for slot, seconds in enumerate((2.5, 3., 3.5, 4., 4.5, 5.), 6):
            t = np.clip(s/max(16., seconds*v), 0., 1.)
            targets[slot] = adjacent*t*t*(3-2*t)
    end, line = obs["corridor_meta"][:2]
    stop = min(line + motion_model.scorer.EGO_FRONT_M, end) - cfg.stop_margin_m
    nominal = motion_model.P.tracker_seed(*args, targets, np.full(motion_model.K, stop), c[:, 15])
    request = nominal[..., 1].copy()
    request[:10] *= np.array([1., 1., 1., 1.2, .85, .85, .75, .65, .65, .45])[:, None]
    request = np.minimum(request, np.where(nominal[..., 1] < 0, nominal[..., 1], cfg.accel_max))
    # Include explicit following and stopping alternatives without braking every free-road seed.
    agents = obs["agents"][:, -1]
    gap = agents[:, 0] - obs["agent_attr"][:, 0]/2 - motion_model.scorer.EGO_FRONT_M
    lead = (agents[:, 6] > 0) & (agents[:, 2] > .7) & (gap > 0) & (abs(agents[:, 1]) < 2.2)
    if lead.any():
        j = np.argmin(np.where(lead, gap, np.inf))
        closing = (agents[j, 4]**2-v*v)/(2*max(gap[j]-cfg.lead_gap_m, .5))
        request[6:10] = np.minimum(request[6:10], closing)
    request[-2:] = np.minimum(request[-2:], np.array([[-.6], [-1.5]]))
    return motion_model.P.tracker_seed(*args, targets, None, None,
                             requests=request.clip(cfg.accel_min, cfg.accel_max)).astype(np.float32)


@torch.inference_mode()
def search(obs, count, seed, population=128, iterations=3, exit_side=0):
    """Keep viable seeds. Optimize local 16-knot residuals only for unsafe paths."""
    if count != motion_model.K:
        raise ValueError("Expected one slot per teacher intent")
    o = {k: torch.as_tensor(v, device="cuda")[None] for k, v in obs.items()}
    base = torch.as_tensor(route_seeds(obs, exit_side), device="cuda")
    rng = torch.Generator(device="cuda").manual_seed(seed)

    def evaluate(u):
        p, angle = policy_model.rollout(o, u)
        features = traffic_features(o, p, u)
        edge, over, stop, excess = features[..., 5:9].unbind(-1)
        violation = over + stop + features[..., 15] + motion_model.slow_contact(o, p) + excess
        cost = 100*(violation + (edge-.05).relu() + features[..., 0])
        return [p[0], u[0], angle[0], edge[0], violation[0]], cost[0]

    best, cost = evaluate(base[None])
    slots = torch.where(cost > 0)[0]
    if slots.numel():
        n = max(8, population//len(slots))
        mean = base.new_zeros(len(slots), 1, motion_model.T, 2)
        std = base.new_tensor([motion_model.P.STEER_RATE_MAX*.09, .22])
        lo = base.new_tensor([-motion_model.P.STEER_RATE_MAX, motion_model.CFG.accel_min])
        hi = base.new_tensor([motion_model.P.STEER_RATE_MAX, motion_model.CFG.accel_max])
        rows = torch.arange(len(slots), device="cuda")[:, None]
        for _ in range(iterations):
            z = mean + std*torch.randn(len(slots), n, motion_model.T, 2, generator=rng, device="cuda")
            delta = F.interpolate(z.flatten(0, 1).transpose(1, 2), size=80,
                                  mode="linear", align_corners=False).transpose(1, 2)
            u = base[slots, None]+delta.reshape(len(slots), n, 80, 2)
            arrays, loss = evaluate(u.clamp(lo, hi).reshape(1, -1, 80, 2))
            loss = loss.view(len(slots), n)+(z/hi).square().mean((-2, -1))
            elite = loss.topk(max(2, n//5), largest=False).indices
            sample = z[rows, elite]
            mean, std = sample.mean(1, keepdim=True), sample.std(1, keepdim=True)
            val, index = loss.min(1)
            better = val < cost[slots]
            idx = (rows[:, 0]*n + index)[better]
            cost[slots[better]] = val[better]
            for dst, src in zip(best, arrays):
                dst[slots[better]] = src[idx]
    return [x.cpu().numpy() for x in best]


def continuation(pool, driver, source, candidates, passed, start, initial, root, case):
    """Replay identical controls under both traffic styles, then follow the frozen policy."""
    from collections import Counter
    from .branching import Outcome, loop, play, read

    paths, u, angle = candidates[:3]
    values = np.zeros((len(passed), 2), np.float32)
    valid = np.zeros_like(values, dtype=bool)
    # Round-robin across intents, taking the highest ranked survivors first.
    order = np.array([0, 6, 10, 12, 14, 3, 7, 11, 13, 15, 1, 2, 4, 5, 8, 9])
    indices = order[passed[order]][:len(passed)//2]
    batch = {}
    for k in indices:
        controls = np.stack((angle[k]/motion_model.P.WHEEL_PER_APPLIED, u[k, :, 1]), -1)
        for style in range(2):
            slot = len(batch)
            folder = root/f"post-{k}-{style}"
            pool.snapshot_copy(source, slot, out=folder, duration=38., assertive=bool(style))
            batch[slot] = DistancePlan(start["pose"], paths[k], controls, initial["distance"]), folder
    if batch:
        play(pool, driver, batch, Counter())
    for k in indices:
        for style in range(2):
            folder = root/f"post-{k}-{style}"
            with (folder/"post.jsonl").open() as stream:
                samples = [json.loads(line) for line in stream]
            if not samples:
                m = read(folder/"metrics.json")
                valid[k, style] = m["end_reason"] in ("collision", "left_strip", "lane_departure") or m["red_violations"] > 0
                continue
            t = initial["t"]
            outcome = Outcome(case["row"], folder, samples, branch_start=t, load_prefix=lambda: loop.episode(root/"source"))
            value, _ = outcome.post(t)
            if value is not None:
                values[k, style] = value
                valid[k, style] = True
    return dict(returns=values, return_valid=valid)


def verify(pool, driver, source, slots, seed, out, min_distance, *, case=None):
    """Source is paused at a policy request. Reject truncated or unsafe eight-second branches."""
    driver.pack(pool)
    row = next(i for i in range(pool.count) if pool.rows[i].slot == source)
    obs = views(driver.rows[row].copy())
    details = pool.details[row]
    ids = {uid: i for i, uid in enumerate(details.ids[:details.count])}
    start = pool.scene(source)
    initial = pool.state(source)
    # Retry once with broader search only when predicted candidates fail on the plant.
    for attempt, (population, iterations) in enumerate(((128, 3), (256, 5))):
        candidates = search(obs, len(slots), seed+attempt, population, iterations)
        result = execute(pool, driver, source, slots, out/str(attempt), min_distance, start, initial, candidates)
        if result["winner"] >= 0:
            break
    frames = result.pop("frames")
    result.update(city_targets(start, frames, obs, ids))
    if case is not None:
        result.update(continuation(pool, driver, source, candidates, result["passed"], start, initial, out, case))
    result["attempt"] = attempt
    return result


def execute(pool, driver, source, slots, out, min_distance, start, initial, candidates, *, measure_route=False,
            traffic=False):
    path, u, angle, edge, violation = candidates
    plans = {}
    traces = {s: [] for s in slots}
    peak = dict.fromkeys(slots, 0.)
    final_offset = np.zeros(len(slots), np.float32)
    speed_error = np.zeros(len(slots), np.float32)
    stop_error = np.zeros(len(slots), np.float32)
    indices = {s: i for i, s in enumerate(slots)}
    response = np.zeros((len(slots), 81, 4), np.float32)
    need = (start.get("exit_need") or {}).get("delta", 0) if not out else 0
    if traffic:
        brakes = pool.hard_brakes(source)
        # Keep the same actor identity across snapshots, including disappearance.
        actors = np.full((len(slots), 16, 3), np.nan, np.float32)
        nearest = min(start["objects"], key=lambda a: math.hypot(a[0], a[1]))
    if measure_route:
        actual = np.zeros((len(slots), 81, 2), np.float32)
        caps = np.zeros((len(slots), 81), np.float32)
    if need or measure_route:
        # Follow the original adjacent centre even after the reference switches lanes.
        origin = views(driver.rows[0])["corridor"].copy()
        yaw = initial["yaw"]
        rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    indicated = np.zeros(len(slots), bool)
    entered = np.zeros(len(slots), bool)
    for i, s in enumerate(slots):
        pool.snapshot_copy(source, s, out=out/str(s) if out else None, duration=8.1)
        controls = np.stack((angle[i]/motion_model.P.WHEEL_PER_APPLIED, u[i, :, 1]), -1)
        plans[s] = DistancePlan(start["pose"], path[i], controls, initial["distance"])
    active = list(slots)
    for step in range(81):
        active = pool.step_until_policy(slots=active)
        if not active:
            break
        if out and step and step % 5 == 0:
            for s in active:
                traces[s].append(pool.scene(s))
        if traffic and step and step % 5 == 0:
            for s in active:
                scene = pool.scene(s)
                for obj in scene["objects"]:
                    if obj[8] == nearest[8]:
                        actors[indices[s], step//5-1] = obj[0], obj[1], obj[3]
                        break
        if step < 80:
            follow(pool, driver, active, plans, step)
        else:
            driver.pack(pool)
        if not out:
            current = views(driver.rows[:len(active)])
            index = [indices[s] for s in active]
            line = current["corridor"][:, 30]
            final_offset[index] = line[:, 0]*line[:, 3]-line[:, 1]*line[:, 2]
            if need:
                indicated[index] |= driver.state[:len(active), 2] == np.sign(need)
            if measure_route or (need and step % 2 == 0):
                states = [pool.state(s) for s in active]
                xy = np.array([[r["x"]-initial["x"], r["y"]-initial["y"]] for r in states]) @ rotation
                if measure_route:
                    actual[index, step] = xy
                    caps[index, step] = line[:, 15]
                if need and step % 2 == 0:
                    at = origin[((xy[:, None]-origin[None, :, :2])**2).sum(-1).argmin(1)]
                    dx, dy = (xy-at[:, :2]).T
                    off = dy*at[:, 2]-dx*at[:, 3]
                    target = at[:, 8 if need < 0 else 9]
                    entered[index] |= (indicated[index] & (at[:, 4] < start["exit_need"]["distance_m"])
                                       & (target*np.sign(need) < 0) & (abs(off-target) < at[:, 5]/4))
            response[index, step] = current["ego_hist"][:, -1, 3:7]
            v = current["ego_hist"][:, -1, 3]
            speed_error[index] += np.abs(v-line[:, 15])/81
            stop_error[index] = np.maximum(stop_error[index], np.where(
                (current["corridor_meta"][:, 4] < 3) & (v < .5),
                np.maximum(0., u[index, min(step, 79), 1]), 0.))
        for i, s in enumerate(active):
            peak[s] = max(peak[s], pool.details[i].measured_edge)
    states = [pool.state(s) for s in slots]
    distance = np.array([state["distance"]-initial["distance"] for state in states])
    measured = np.array([peak[s] for s in slots])
    completed = np.array([(s in active if not out else len(traces[s]) == 16) and state["t"]-initial["t"] >= 7.999
                          for s, state in zip(slots, states)])
    events = {key: np.array([state[key]-initial[key] for state in states])
              for key in ("collisions", "red", "emergencies")}
    ok = completed & (edge <= .05) & (violation == 0) & (measured <= .05) & (distance >= min_distance)
    for counts in events.values():
        ok &= counts == 0
    winner = int(np.argmax(np.where(ok, distance, -np.inf))) if ok.any() else -1
    result = dict(distance=distance, measured=measured, edge=edge, passed=ok, controls=u,
                  final_offset=final_offset, speed_error=speed_error, stop_error=stop_error,
                  completed=completed, winner=winner, intent=np.asarray(INTENTS),
                  frames=traces[slots[winner]] if winner >= 0 else [], **events)
    if not out:
        result.update(indicated=indicated, entered=entered)
        if measure_route:
            # Candidate order is the snapshot target order, even after individual slots finish.
            result.pop("intent")
            result.update(actual_xy=actual[:, 1:], allowed_m=caps[:, 1:].sum(1)*motion_model.CFG.dt)
        v, a, yaw_rate, steer = response.transpose(2, 0, 1)
        if traffic:
            result.update(hard_brakes=np.array([pool.hard_brakes(s)-brakes for s in slots]),
                          arrived=np.array([r["end"] == "arrived" for r in states]),
                          elapsed=np.array([r["t"]-initial["t"] for r in states]),
                          end=np.array([r["end"] for r in states]), actor=actors, initial_actor=nearest,
                          jerk_p95=np.percentile(abs(np.diff(a)/motion_model.CFG.dt), 95, axis=1))
        result["ride"] = np.stack(((a[:, 1:]**2).mean(1), abs(v*yaw_rate).max(1),
                                   ((np.diff(a)/motion_model.CFG.dt)**2).mean(1),
                                   abs(np.diff(steer)/motion_model.CFG.dt).max(1)), axis=1)
    return result


def city_targets(start, frames, obs, ids):
    """Future in the original ego frame, indexed by the observation packer's actor ordering."""
    truth = np.zeros((32, 16, 2), np.float32)
    valid = np.zeros((32, 16), bool)
    condition = np.zeros((16, 4), np.float32)
    for j, scene in enumerate(frames):
        pose = scene["pose"]
        condition[j, :2] = road.to_ego(start["pose"], np.asarray([pose[:2]]))[0]
        condition[j, 2:] = math.remainder(pose[2]-start["pose"][2], math.tau), scene["ego"]["v"]
        for obj in scene["objects"]:
            if obj[8] in ids:
                k = ids[obj[8]]
                pos = road.to_world(pose, np.asarray([obj[:2]]))
                truth[k, j] = road.to_ego(start["pose"], pos)[0]
                valid[k, j] = True
    return dict(**obs, truth=truth, valid=valid, condition=condition)


def collect(plan, checkpoint, out, role, min_distance):
    """Run to each requested policy tick, then fork all K alternatives from that snapshot."""
    from pathlib import Path
    from tempfile import TemporaryDirectory
    from .splits import checked
    from .branching import CityVec, loop
    from .policy_driver import PolicyDriver

    source_driver = PolicyDriver(checkpoint, safety_limits=True)
    driver = PolicyDriver(checkpoint, safety_limits=True, batch_size=motion_model.K)
    out.mkdir(parents=True, exist_ok=True)
    for index, case in enumerate(plan):
        row = checked(role, case["row"])
        dest = out/f"{role}-{index}.npz"
        if dest.exists():
            raise FileExistsError(dest)
        tick = case["index"]
        args = loop.parity_args(row["args"].copy())
        args[args.index("--seconds")+1] = str(tick*.1+39.)
        with TemporaryDirectory(dir=out) as folder, CityVec(motion_model.K+1) as pool:
            root = Path(folder)
            source = motion_model.K
            pool.configure(source, [*args, "--out", str(root/"source")])
            for step in range(tick+1):
                if not pool.step_until_policy(slots=[source]):
                    break
                if step < tick:
                    source_driver.enqueue_pool(pool)
                    source_driver.collect().submit(pool)
                    continue
                record = verify(pool, driver, source, range(motion_model.K), row["seed"], root, min_distance, case=case)
                np.savez_compressed(dest, **record, strip=row["strip"], seed=row["seed"], tick=tick)
                print(row["name"], tick, int(record["passed"].sum()), flush=True)


if __name__ == "__main__":
    import argparse
    from pathlib import Path
    from .branching import read

    parser = argparse.ArgumentParser()
    parser.add_argument("plan", type=Path, help="분기 주행 계획 JSON")
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--role", choices=("train", "val"), required=True)
    parser.add_argument("--min-distance", type=float, required=True)
    args = parser.parse_args()
    collect(read(args.plan), args.checkpoint, args.out.resolve(), args.role, args.min_distance)
