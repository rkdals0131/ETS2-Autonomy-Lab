"""CEM proposal search and distance-indexed verification on live CityVec snapshots."""
import numpy as np
import torch
from torch.nn import functional as F

from . import v3, v4
from .v3_stage5_branches import DistancePlan, follow
from .v3_obs import views
from mppi import road


@torch.inference_mode()
def search(obs, count, seed, population=256, iterations=4):
    """Optimize in the same action space as the actor, without a lane or steering anchor."""
    o = {k: torch.as_tensor(v, device="cuda")[None] for k, v in obs.items()}
    rng = torch.Generator(device="cuda").manual_seed(seed)
    mu = torch.zeros(1, 8, 2, device="cuda")
    scale = torch.ones_like(mu)
    best = []
    for _ in range(iterations):
        z = mu + scale*torch.randn(population, 8, 2, generator=rng, device="cuda")
        knots = F.interpolate(z.transpose(1, 2), size=v3.T, mode="linear", align_corners=False)
        u = v4.V4Proposal.decode(knots.transpose(1, 2).reshape(-1, v3.K, v3.T, 2)).view(1, population, 80, 2)
        p, angle = v4.rollout(o, u)
        features = v3.physics(o, p, u)
        edge, over, stop, excess, progress, acc, lat, jerk, rate = features[..., 5:14].unbind(-1)
        contact = v3.slow_contact(o, p)
        distance = p[..., 3].sum(-1)*.1
        violation = over + stop + features[..., 15] + contact + excess
        cost = .15*acc + .6*(lat-1.2).relu().square() + .45*jerk + .80*rate
        score = 3*progress + 2.5*(-cost).exp() + distance - 100*(violation+(edge-.05).relu())
        elite = score[0].topk(population//8).indices
        mu, scale = z[elite].mean(0), z[elite].std(0).clamp_min(.08)
        idx = score[0].topk(count).indices
        best.append((score[0, idx], p[0, idx], u[0, idx], angle[0, idx], edge[0, idx], violation[0, idx]))
    score, path, controls, angle, edge, violation = [torch.cat(x) for x in zip(*best)]
    ix = score.topk(count).indices
    return [v[ix].cpu().numpy() for v in (path, controls, angle, edge, violation)]


def verify(pool, driver, source, slots, seed, out, min_distance):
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
        if "winner" in result:
            frames = result.pop("frames")
            result.update(city_targets(start, frames, obs, ids))
            break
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
    distance = np.array([pool.state(s)["distance"]-initial["distance"] for s in slots])
    measured = np.array([peak[s] for s in slots])
    ok = (edge <= .05) & (violation == 0) & (measured <= .05) & (distance >= min_distance)
    for i, s in enumerate(slots):
        state = pool.state(s)
        ok[i] &= (len(traces[s]) == 16 and state["t"]-initial["t"] >= 7.999 and
                  all(state[k] == initial[k] for k in ("collisions", "red", "emergencies")))
    result = dict(distance=distance, measured=measured, edge=edge, passed=ok, controls=u)
    if ok.any():
        j = int(np.argmax(np.where(ok, distance, -np.inf)))
        result["winner"] = j
        result["frames"] = traces[slots[j]]
    return result


def city_targets(start, frames, obs, ids):
    """Future in the original ego frame, indexed by the observation packer's actor ordering."""
    truth = np.zeros((32, 16, 2), np.float32)
    valid = np.zeros((32, 16), bool)
    condition = np.zeros((16, 4), np.float32)
    for j, scene in enumerate(frames):
        pose = scene["pose"]
        condition[j, :2] = road.to_ego(start["pose"], np.asarray([pose[:2]]))[0]
        condition[j, 2:] = pose[2]-start["pose"][2], scene["ego"]["v"]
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

    driver = V3Driver(checkpoint, hybrid=True, batch_size=v3.K)
    out.mkdir(parents=True, exist_ok=False)
    for index, case in enumerate(plan):
        row = checked(role, case["row"])
        tick = case["index"]
        args = loop.parity_args(row["args"].copy())
        args[args.index("--seconds")+1] = str(tick*.1+9.)
        with TemporaryDirectory(dir=out) as folder, CityVec(v3.K+1) as pool:
            root = Path(folder)
            source = v3.K
            pool.configure(source, [*args, "--out", str(root/"source")])
            for step in range(tick+1):
                if not pool.step_until_policy(slots=[source]):
                    break
                if step < tick:
                    driver.enqueue_pool(pool)
                    driver.collect().submit(pool)
                    continue
                record = verify(pool, driver, source, range(v3.K), row["seed"], root, min_distance)
                np.savez_compressed(out/f"{role}-{index}.npz", **record)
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
