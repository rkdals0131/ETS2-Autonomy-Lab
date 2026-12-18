"""CEM proposal search and distance-indexed verification on live CityVec snapshots."""
import json
import math
import numpy as np
import torch
from torch.nn import functional as F

from . import v3, v4
from .v3_stage5_branches import DistancePlan, follow
from .v3_obs import views
from mppi import road


INTENTS = ("progress", "yield", "left", "right")


def traffic_features(o, paths, controls):
    """A constant-velocity occupancy per observed actor, independent of the student."""
    agents = o["agents"][:, :, -1]
    ids = torch.arange(agents.size(1), device=agents.device)[None]
    times = torch.arange(1, v3.T+1, device=agents.device)*.5
    velocity = agents[..., 2:4]*agents[..., 4:5]
    xy = agents[..., None, :2] + velocity[..., None, :]*times[:, None]
    motion = torch.cat((xy, velocity[..., None, :].expand_as(xy)), -1)
    future = motion[:, None, :, None].expand(-1, paths.size(1)+1, -1, -1, -1, -1)
    world = future, future.new_zeros(future.shape[:4]), agents[..., 6].bool()
    return v3.physics(o, paths, controls, ids, world)


@torch.inference_mode()
def search(obs, count, seed, population=256, iterations=4):
    """Run independent CEM distributions, keeping an equal quota for each intent."""
    o = {k: torch.as_tensor(v, device="cuda")[None] for k, v in obs.items()}
    rng = torch.Generator(device="cuda").manual_seed(seed)
    groups = len(INTENTS)
    if count % groups:
        raise ValueError("의도별로 같은 수의 후보 슬롯이 필요합니다.")
    per = population//groups
    mu = torch.zeros(groups, 1, 8, 2, device="cuda")
    scale = torch.ones_like(mu)
    best = []
    for _ in range(iterations):
        z = mu + scale*torch.randn(groups, per, 8, 2, generator=rng, device="cuda")
        knots = F.interpolate(z.flatten(0, 1).transpose(1, 2), size=v3.T, mode="linear", align_corners=False)
        u = v4.V4Proposal.decode(knots.transpose(1, 2).reshape(-1, v3.K, v3.T, 2)).view(1, population, 80, 2)
        p, angle = v4.rollout(o, u)
        features = traffic_features(o, p, u)
        edge, over, stop, excess, progress, acc, lat, jerk, rate = features[..., 5:14].unbind(-1)
        violation = over + stop + features[..., 15] + v3.slow_contact(o, p) + excess
        cost = .15*acc + .6*(lat-1.2).relu().square() + .45*jerk + .80*rate
        distance = p[..., 3].sum(-1)*.1
        _, offset = v3.project(o["corridor"], p[:, :, -1, :2])
        lateral = (offset / o["corridor"][:, 30, 5:6].clamp_min(1.)).clamp(-1, 1)
        # The projection is a search prior. Only measured contacts become labels.
        penalty = 100*(violation + (edge-.05).relu() + features[..., 0])
        reward = torch.stack((3*progress + distance, -p[..., -1, 3] - distance/8,
                              3*(progress+lateral), 3*(progress-lateral)))
        group = torch.arange(groups, device="cuda")
        intent = reward.reshape(groups, groups, per)[group, group]
        score = intent + (2.5*(-cost).exp()-penalty).view(groups, per)
        elite = z[group[:, None], score.topk(per//8).indices]
        mu, scale = elite.mean(1, keepdim=True), elite.std(1, keepdim=True).clamp_min(.08)
        values, idx = score.topk(count//groups)
        ix = idx + group[:, None]*per
        best.append((values, p[0, ix], u[0, ix], angle[0, ix], edge[0, ix], violation[0, ix]))
    score, *arrays = [torch.cat(x, dim=1) for x in zip(*best)]
    ix = score.topk(count//groups).indices
    return [x[group[:, None], ix].flatten(0, 1).cpu().numpy() for x in arrays]


def continuation(pool, driver, source, candidates, passed, start, initial, root, case, role):
    """Replay identical controls under both traffic styles, then follow the frozen policy."""
    from collections import Counter
    from .v3_stage5_branches import play
    from .v3_stage5_data import Outcome, read

    paths, u, angle = candidates[:3]
    values = np.zeros((len(passed), 2), np.float32)
    valid = np.zeros_like(values, dtype=bool)
    # Round-robin across intents, taking the highest ranked survivors first.
    order = np.arange(len(passed)).reshape(len(INTENTS), -1).T.flatten()
    indices = order[passed[order]][:len(passed)//2]
    batch = {}
    for k in indices:
        controls = np.stack((angle[k]/v3.P.WHEEL_PER_APPLIED, u[k, :, 1]), -1)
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
            outcome = Outcome(case["row"], folder, samples, branch=(role, t), origin=root/"source")
            value, _ = outcome.post(t)
            if value is not None:
                values[k, style] = value
                valid[k, style] = True
    return dict(returns=values, return_valid=valid)


def verify(pool, driver, source, slots, seed, out, min_distance, *, case=None, role=None):
    """Source is paused at a policy request. Reject truncated or unsafe eight-second branches."""
    driver.pack(pool)
    row = next(i for i in range(pool.count) if pool.rows[i].slot == source)
    obs = views(driver.rows[row].copy())
    details = pool.details[row]
    ids = {uid: i for i, uid in enumerate(details.ids[:details.count])}
    start = pool.scene(source)
    initial = pool.state(source)
    # Retry once with broader search only when predicted candidates fail on the plant.
    for attempt, (population, iterations) in enumerate(((256, 4), (1024, 8))):
        candidates = search(obs, len(slots), seed+attempt, population, iterations)
        result = execute(pool, driver, source, slots, out/str(attempt), min_distance, start, initial, candidates)
        if result["winner"] >= 0:
            break
    frames = result.pop("frames")
    result.update(city_targets(start, frames, obs, ids))
    if case is not None:
        result.update(continuation(pool, driver, source, candidates, result["passed"], start, initial, out, case, role))
    result["attempt"] = attempt
    return result


def execute(pool, driver, source, slots, out, min_distance, start, initial, candidates):
    path, u, angle, edge, violation = candidates
    plans = {}
    traces = {s: [] for s in slots}
    peak = dict.fromkeys(slots, 0.)
    for i, s in enumerate(slots):
        pool.snapshot_copy(source, s, out=out/str(s), duration=8.1)
        controls = np.stack((angle[i]/v3.P.WHEEL_PER_APPLIED, u[i, :, 1]), -1)
        plans[s] = DistancePlan(start["pose"], path[i], controls, initial["distance"])
    active = list(slots)
    for step in range(81):
        active = pool.step_until_policy(slots=active)
        if not active:
            break
        if step and step % 5 == 0:
            for s in active:
                traces[s].append(pool.scene(s))
        if step < 80:
            follow(pool, driver, active, plans, step)
        else:
            driver.pack(pool)
        for i, s in enumerate(active):
            peak[s] = max(peak[s], pool.details[i].measured_edge)
    states = [pool.state(s) for s in slots]
    distance = np.array([state["distance"]-initial["distance"] for state in states])
    measured = np.array([peak[s] for s in slots])
    completed = np.array([len(traces[s]) == 16 and state["t"]-initial["t"] >= 7.999
                          for s, state in zip(slots, states)])
    events = {key: np.array([state[key]-initial[key] for state in states])
              for key in ("collisions", "red", "emergencies")}
    ok = completed & (edge <= .05) & (violation == 0) & (measured <= .05) & (distance >= min_distance)
    for counts in events.values():
        ok &= counts == 0
    winner = int(np.argmax(np.where(ok, distance, -np.inf))) if ok.any() else -1
    result = dict(distance=distance, measured=measured, edge=edge, passed=ok, controls=u,
                  completed=completed, winner=winner, intent=np.repeat(INTENTS, len(slots)//len(INTENTS)),
                  frames=traces[slots[winner]] if winner >= 0 else [], **events)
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
    from .v3_stage5_data import checked
    from .v3_stage5_branches import CityVec, V3Driver, loop

    source_driver = V3Driver(checkpoint, hybrid=True)
    driver = V3Driver(checkpoint, hybrid=True, batch_size=v3.K)
    out.mkdir(parents=True, exist_ok=True)
    for index, case in enumerate(plan):
        row = checked(role, case["row"])
        dest = out/f"{role}-{index}.npz"
        if dest.exists():
            raise FileExistsError(dest)
        tick = case["index"]
        args = loop.parity_args(row["args"].copy())
        args[args.index("--seconds")+1] = str(tick*.1+39.)
        with TemporaryDirectory(dir=out) as folder, CityVec(v3.K+1) as pool:
            root = Path(folder)
            source = v3.K
            pool.configure(source, [*args, "--out", str(root/"source")])
            for step in range(tick+1):
                if not pool.step_until_policy(slots=[source]):
                    break
                if step < tick:
                    source_driver.enqueue_pool(pool)
                    source_driver.collect().submit(pool)
                    continue
                record = verify(pool, driver, source, range(v3.K), row["seed"], root, min_distance, case=case, role=role)
                np.savez_compressed(dest, **record, strip=row["strip"], seed=row["seed"], tick=tick)
                print(row["name"], tick, int(record["passed"].sum()), flush=True)


if __name__ == "__main__":
    import argparse
    from pathlib import Path
    from .v3_stage5_data import read

    parser = argparse.ArgumentParser()
    parser.add_argument("plan", type=Path, help="Stage 5 분기 계획 JSON")
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--role", choices=("train", "val"), required=True)
    parser.add_argument("--min-distance", type=float, required=True)
    args = parser.parse_args()
    collect(read(args.plan), args.checkpoint, args.out.resolve(), args.role, args.min_distance)
