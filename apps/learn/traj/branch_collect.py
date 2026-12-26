"""short-horizon: sample only extracted, disjoint road strips and verify empty-road branches."""
import argparse
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import torch

from . import motion_model, policy_model, branch_teacher as teacher
from .observation import views
from .branching import CityVec
from .policy_driver import PolicyDriver
from .splits import checked

TRAIN = ("s42-de-city-2500", "s42-de-start", "s42-drive2-exit", "s42-drive3-city",
         "s42-drive4-rb", "s42-drive4-road1", "s42-drive4-road2", "s42-drive4-road3",
         "s42-drive4-town", "s42-sd-koln", "s57-hannover", "s51-han-10R")
BASE_VAL = ("s42-drive5-city", "s51-mon-01L", "s56-bremen")
EXIT_VAL = ("s51-mon-02R", "s51-han-12S", "s56-lille", "s57-montpellier", "s68-frankfurt", "s47-sd-origin")
VAL = BASE_VAL + EXIT_VAL
INDEPENDENT = ("s56-berlin", "s56-bordeaux", "s68-dresden")
QUOTA = dict(start=15, straight=15, curve=20, turn=15, recovery=20, stop=15)


def strip_data(name):
    from map_sanity import load
    if name not in TRAIN + VAL + INDEPENDENT:
        raise ValueError(name)
    return load(Path("apps/sim/out")/("maps-"+name[:3])/(name+".strip.json"))


def options(strip, pose, speed, limit, offset, seed, duration):
    args = ["--map-name", strip["name"], "--start", ",".join(map(str, pose)), "--start-speed", str(speed),
            "--start-offset-m", str(offset), "--set-speed", str(limit), "--seconds", str(duration),
            "--seed", str(seed), "--no-traffic", "--overtake", "auto", "--ets2-parity"]
    for key in ("graph", "route", "junctions", "signals"):
        if strip.get(key):
            args.extend(("--"+key, strip[key]))
    return args


def samples(strip):
    from map_sanity import load
    graph = load(Path(strip["graph"]))
    poses = []
    for lane in graph["lanes"]:
        if not lane["on_route"] or lane.get("player_blocked") or lane["kind"] != "road":
            continue
        xy = np.asarray(lane["points"])[:, :2]
        for a, b in zip(xy, xy[1:]):
            dx, dy = b-a
            length = math.hypot(dx, dy)
            if length > .1:
                poses.append((a, b-a, length, math.degrees(math.atan2(dy, dx))))
    lengths = np.array([x[2] for x in poses])
    return poses, lengths/lengths.sum()


def classify(o, offset):
    c = o["corridor"]
    end, line, _, speed = o["corridor_meta"][:4]
    if end < 20 or line < 3 + speed*speed/6 or c[30, 5] <= 0:
        return None
    if offset:
        return "recovery" if line > 75 and abs(c[30, 1]) >= .28 else None
    if line < max(28., speed*7):
        return "stop"
    if speed < .5:
        return "start"
    angle = np.ptp(np.unwrap(np.arctan2(c[30:91, 3], c[30:91, 2])))
    if angle >= .45 and o["map_attr"][:, 5].any():
        return "turn"
    if angle >= .09:
        return "curve"
    return "straight"


def expert_targets(row, bucket):
    """Separate physically safe actions from useful demonstrations."""
    ok = row["passed"]
    u = row["controls"]
    accel = u[:, :5, 1].mean(1)
    distance = row["distance"]
    progress = np.clip(distance/max(1., distance[ok].max(initial=0)), 0, 1)
    smooth = np.exp(-np.abs(np.diff(u[..., 1], axis=1)).mean(1)*4 - np.abs(u[..., 0]).mean(1))
    center = np.exp(-np.abs(row["final_offset"]))
    track = np.exp(-row["speed_error"]/5.)
    score = 3*progress + 2*track + smooth + center - row["stop_error"]
    eligible = ok.copy()
    if bucket == "start":
        eligible &= (accel > .3) & (distance > 6)
    elif bucket == "recovery":
        eligible &= abs(row["final_offset"]) < abs(row["corridor"][30, 1])
    if bucket != "stop":
        eligible &= (progress >= .75) & (distance > 6)
    else:
        eligible &= row["stop_error"] < .3
    top = np.argsort(-np.where(eligible, score, -np.inf))[:6]
    mask = np.zeros_like(ok)
    mask[top] = eligible[top]
    return mask


def source(pool, driver, args, root):
    pool.configure(motion_model.K, [*args, "--out", str(root)], safety_limits=False)
    if not pool.step_until_policy(slots=[motion_model.K]):
        return None
    driver.pack(pool)
    return views(driver.rows[0].copy())


def branch(pool, driver, candidates):
    s = motion_model.K
    result = teacher.execute(pool, driver, s, range(s), None, 0., pool.scene(s), pool.state(s), candidates)
    result.pop("frames")
    return result


def anchor_cases(folder, count, seed):
    """Reuse only starting poses. Alternate initial and policy-visited snapshots."""
    rng = np.random.default_rng(seed)
    groups = {k: [] for k in (*QUOTA, "left", "right")}
    for path in sorted(folder.glob("train-*.npz")):
        with np.load(path) as z:
            strip = str(z["strip"])
            if strip not in TRAIN:
                raise ValueError(strip)
            key = str(z["bucket"])
            if key == "exit":
                key = "left" if z["corridor_meta"][5] < 0 else "right"
            groups[key].append((strip, json.loads(str(z["args"]))))
    for key, items in groups.items():
        if len(items) < count:
            raise ValueError(f"{key} has only {len(items)} training starts")
        rng.shuffle(items)
    for i in range(count):
        for key, items in groups.items():
            strip, opts = items[i]
            checked("train", dict(args=opts, strip=strip, name=strip))
            if "--no-traffic" not in opts:
                raise ValueError("Expected empty training road")
            tick = int(rng.integers(10, 41)) if i % 2 else 0
            opts[opts.index("--seconds")+1] = str(9+tick/10)
            yield key, strip, opts, tick


def road_start(lane, s):
    xy = np.array(lane["points"])[:, :2]
    d = np.r_[0., np.linalg.norm(np.diff(xy, axis=0), axis=1).cumsum()]
    i = np.searchsorted(d, s)
    dx, dy = xy[i]-xy[i-1]
    return [*(np.interp(s, d, col) for col in xy.T), math.degrees(math.atan2(dy, dx))]



def traffic_cases(rounds, seed):
    """Use two converging lanes for a moving cut-in, with no actor teleportation."""
    from map_sanity import load
    roads = {}
    for name in ("s42-drive2-exit", "s42-drive4-rb", "s57-hannover"):
        strip = strip_data(name)
        roads[name] = strip, {lane["id"]: lane for lane in load(Path(strip["graph"]))["lanes"]}
    rng = np.random.default_rng(seed)
    for i in range(rounds):
        for key in ("follow", "stopped", "cut_in", "change", "merge", "roundabout"):
            name = "s42-drive2-exit"
            lane, station, speed = "r:4cd14de497268b6b:f:1", 15., 45.
            other, at, pace = lane, 63., 24.
            if key == "stopped":
                pace = 0.
            elif key in ("cut_in", "merge"):
                station, speed = 95., 52.
                other = "j:4cd14de478a68b6c:3"
                at, pace = (14., 28.) if key == "cut_in" else (6., 39.)
            elif key == "change":
                name = "s57-hannover"
                lane, station = "r:456b66acf76c00dd:f:2", 50.
                other, at, pace = lane, 95., 18.
            elif key == "roundabout":
                name, lane, station, speed = "s42-drive4-rb", "r:2f99e81866874ef5:f:0", 37., 29.
                other, at, pace = "j:2f99e818b0074f4a:9", 5., 16.
            strip, lanes = roads[name]
            tick = int(rng.integers(3, 14))
            pose = road_start(lanes[lane], station+rng.uniform(-5, 5))
            opts = options(strip, pose, speed+rng.uniform(-4, 4), 80, 0., int(rng.integers(1, 2**30)), 11)
            if pace:
                pace += rng.uniform(-4, 4)
            rule = f"speed={pace};initial={pace}" if pace else "stand=1"
            opts.extend(["--inject", f"lane={other};s={at};at=0;{rule}",
                         "--ai-style", "assertive" if i % 2 else "normal"])
            checked("train", dict(args=opts, strip=name, name=name))
            yield key, name, opts, tick


def traffic_exits(folder, count, seed):
    """Natural traffic at the same left/right training approaches as the empty planner."""
    for key, name, opts, tick in anchor_cases(folder, count, seed):
        if key not in ("left", "right"):
            continue
        opts.remove("--no-traffic")
        opts.extend(["--density", "18", "--ai-style", "assertive" if tick else "normal"])
        tick = max(tick, 4)
        opts[opts.index("--seconds")+1] = str(9+tick/10)
        yield key, name, opts, tick


@torch.inference_mode()
def collect_anchors(args):
    """Measure the deployed FP16 proposals, including all rejected alternatives."""
    torch.set_num_threads(1)
    args.out.mkdir(parents=True, exist_ok=False)
    checkpoint = args.model
    if args.road_preview is not None or args.lane_spread is not None:
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)
        if "proposal.duration" not in state["model"]:
            raise ValueError("Expected an intent checkpoint")
        if args.road_preview is not None:
            state["model"]["proposal.limits"] = policy_model.RoadIntentProposal().limits
            state["model"]["proposal.preview_s"] = torch.tensor(args.road_preview)
        if args.lane_spread is not None:
            state["model"]["proposal.lane_spread"] = torch.tensor(args.lane_spread)
        checkpoint = args.out/"proposal.pt"
        torch.save(state, checkpoint)
    policy = PolicyDriver(checkpoint, value_weight=0.)
    if not isinstance(policy.net.proposal, policy_model.IntentProposal):
        raise ValueError("Expected an intent checkpoint")
    driver = PolicyDriver(checkpoint, batch_size=motion_model.K)
    if args.traffic and not args.anchors_from:
        cases = traffic_cases(args.count, args.seed)
    else:
        cases = (traffic_exits if args.traffic else anchor_cases)(args.anchors_from, args.count, args.seed)
    with TemporaryDirectory(dir=args.out) as folder, CityVec(motion_model.K+1, threads=6) as pool:
        for i, (key, strip, opts, tick) in enumerate(cases):
            slot = motion_model.K
            pool.configure(slot, [*opts, "--out", str(Path(folder)/str(i))], safety_limits=False)
            for step in range(tick+1):
                if not pool.step_until_policy(slots=[slot]):
                    break
                policy.enqueue_pool(pool)
                action = policy.collect()
                if step < tick:
                    action.submit(pool)
                    continue
                driver.pack(pool)
                obs = views(policy.rows[0].copy())
                scene = pool.scene(slot)
                if args.traffic and not scene["objects"]:
                    if args.anchors_from:
                        print(i, key, "no observed traffic", flush=True)
                        continue
                    raise ValueError(f"No observed actor for {key} at tick {tick}")
                paths, u, feat = (policy.result[k][0].float().cpu().numpy()
                                  for k in ("paths", "controls", "features"))
                angle = policy_model.rollout(policy.obs, policy.result["controls"])[1][0].cpu().numpy()
                violation = (feat[:, 6:8] > 0).any(1) | (feat[:, 15] > 0)
                candidates = paths, u, angle, feat[:, 5], violation
                row = teacher.execute(pool, driver, slot, range(slot), None, 0., scene,
                                      pool.state(slot), candidates, measure_route=True, traffic=args.traffic)
                row.pop("frames")
                if args.traffic:
                    row.update(prev_plan=obs["prev_plan"], prev_valid=obs["prev_valid"],
                               prior=action.scores[0].copy(), actor_count=len(scene["objects"]))
                with (args.out/f"train-{i}.npz").open("xb") as f:
                    np.savez_compressed(f, **row, paths=paths, features=feat, corridor=obs["corridor"],
                                        corridor_meta=obs["corridor_meta"], bucket=key, tick=tick, strip=strip,
                                        args=json.dumps(opts), checkpoint=policy.checkpoint_id["sha256"])
                print(i, key, tick, int(row["completed"].sum()), int(row["entered"].sum()), flush=True)


def exit_starts(pool, driver, names, folder):
    """Probe extracted multi-lane roads. The simulator determines the actual rank gap."""
    from map_sanity import load
    starts = {}
    for name in names:
        strip = strip_data(name)
        for lane in load(Path(strip["graph"]))["lanes"]:
            if (lane["kind"] != "road" or not lane["route_item"] or lane["lanes_in_group"] < 2
                    or lane.get("player_blocked")):
                continue
            xy = np.asarray(lane["points"])[:, :2]
            stations = np.r_[0., np.hypot(*np.diff(xy, axis=0).T).cumsum()]
            for distance in np.arange(min(40., stations[-1]/2), stations[-1], 100.):
                k = np.searchsorted(stations, distance, side="right")
                direction = (xy[k]-xy[k-1])/(stations[k]-stations[k-1])
                center = xy[k-1]+(distance-stations[k-1])*direction
                yaw = math.degrees(math.atan2(*direction[::-1]))
                opts = options(strip, [*center, yaw], 35, 70, 0., 1, 9)
                obs = source(pool, driver, opts, folder/"scan")
                if obs is None:
                    continue
                delta, left = obs["corridor_meta"][5:]
                if (1 <= abs(delta) <= 3 and 45 <= left <= 270
                        and obs["corridor"][30, 8 if delta < 0 else 9] != 0):
                    starts.setdefault(int(delta), []).append((strip, center, direction, yaw))
    return starts


def collect_exits(args):
    """Balance observed rank gaps and retain measured alternatives for ranking."""
    from .policy_driver import lane_lever
    torch.set_num_threads(1)
    names = TRAIN if args.role == "train" else BASE_VAL
    if args.extra_exits:
        names = EXIT_VAL
    rng = np.random.default_rng(args.seed)
    driver = PolicyDriver(args.model, batch_size=motion_model.K)
    args.out.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.out) as folder, CityVec(motion_model.K+1, threads=6) as pool:
        starts = exit_starts(pool, driver, names, Path(folder))
        print("starts", {k: len(v) for k, v in starts.items()}, flush=True)
        counts = dict.fromkeys(starts, 0)
        attempts = dict.fromkeys(starts, 0)
        for _ in range(10*args.exits):
            if not starts or sum(counts.values()) >= args.exits:
                break
            delta = min(starts, key=lambda k: counts[k]+attempts[k]/8)
            group = starts[delta]
            attempts[delta] += 1
            strip, center, direction, yaw = group[rng.integers(len(group))]
            pose = [*(center+direction*rng.uniform(-20., 20.)), yaw]
            seed = int(rng.integers(1, 2**30))
            speed = int(rng.integers(20, 56))
            opts = options(strip, pose, speed, int(rng.choice([50, 60, 70, 90])), 0., seed, 9)
            checked("train", dict(args=opts, strip=strip["name"], name=strip["name"]))
            obs = source(pool, driver, opts, Path(folder)/str(seed))
            if obs is None:
                continue
            gap, left = obs["corridor_meta"][5:]
            if gap != delta or not 4*speed/3.6 < left <= 250:
                continue
            side = int(np.sign(delta))
            candidates = teacher.search(obs, motion_model.K, seed, exit_side=side)
            corridor = torch.from_numpy(obs["corridor"]).expand(motion_model.K, -1, -1)
            lever = lane_lever(torch.from_numpy(candidates[0]), corridor, torch.zeros(motion_model.K)).numpy()
            eligible = (lever == side) & (candidates[3] <= .05) & (candidates[4] == 0)
            if not eligible.any():
                continue
            row = branch(pool, driver, candidates)
            expert = eligible & row["entered"] & row["passed"]
            if not expert.any():
                continue
            row.update(obs, expert=expert, bucket="exit", seed=seed, strip=strip["name"],
                       args=json.dumps(opts), offset=0.)
            path = args.out/f"{args.role}-{args.seed}-{sum(counts.values())}.npz"
            with path.open("xb") as f:
                np.savez_compressed(f, **row)
            counts[delta] += 1
        print("collected", counts, "attempts", attempts)


def collect(args):
    torch.set_num_threads(1)
    names = TRAIN if args.role == "train" else BASE_VAL
    rng = np.random.default_rng(args.seed)
    driver = PolicyDriver(args.model, batch_size=motion_model.K)
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    strips = [strip_data(n) for n in names]
    lanes = [samples(z) for z in strips]
    counts = np.zeros((len(names), len(QUOTA)), int)
    with TemporaryDirectory(dir=out) as folder, CityVec(motion_model.K+1, threads=6) as pool:
        for j, (bucket, fraction) in enumerate(QUOTA.items()):
            goal = round(args.count*fraction/100)
            attempts = np.zeros(len(names), int)
            for _ in range(100*goal):
                if counts[:, j].sum() >= goal:
                    break
                i = int(np.argmin(counts[:, j] + attempts/30))
                attempts[i] += 1
                strip = strips[i]
                points, weights = lanes[i]
                origin, delta, _, h = points[rng.choice(len(points), p=weights)]
                pose = [*(origin + rng.random()*delta), h]
                offset = float(rng.choice([-1, 1])*rng.uniform(.3, 1.)) if bucket == "recovery" else 0.
                speed = 0 if bucket == "start" else int(rng.integers(15, 46))
                if bucket in ("turn", "stop"):
                    speed = int(rng.integers(7, 27))
                limit = int(rng.choice([30, 40, 50, 60, 70, 90]))
                seed = int(rng.integers(1, 2**30))
                opts = options(strip, pose, speed, limit, offset, seed, 9)
                checked("train", dict(args=opts, strip=names[i], name=names[i]))
                obs = source(pool, driver, opts, Path(folder)/str(seed))
                if obs is None or classify(obs, offset) != bucket:
                    continue
                candidates = teacher.search(obs, motion_model.K, seed)
                row = branch(pool, driver, candidates)
                row.update(obs)
                row["expert"] = expert_targets(row, bucket)
                dest = out/f"{args.role}-{args.seed}-{counts.sum()}.npz"
                with dest.open("xb") as stream:
                    np.savez_compressed(stream, **row, bucket=bucket, seed=seed, strip=names[i],
                                        args=json.dumps(opts), offset=offset)
                counts[i, j] += 1
            print(bucket, counts[:, j].tolist(), int(counts[:, j].sum()), flush=True)


def approaches(args):
    """Resample the last few metres of red approaches from the training split only."""
    torch.set_num_threads(1)
    rng = np.random.default_rng(args.seed)
    sources = []
    for path in sorted(args.out.glob("train-*.npz")):
        with np.load(path) as z:
            if str(z["strip"]) in TRAIN and 8 < z["corridor_meta"][4] < 60:
                sources.append(path)
    driver = PolicyDriver(args.model, batch_size=motion_model.K)
    count = 0
    with TemporaryDirectory(dir=args.out) as folder, CityVec(motion_model.K+1) as pool:
        for index in rng.permutation(len(sources)*5):
            if count >= args.approach:
                break
            with np.load(sources[index % len(sources)]) as z:
                opts = json.loads(str(z["args"]))
                x, y, h = map(float, opts[opts.index("--start")+1].split(","))
                angle = math.radians(h)
                distance = z["corridor_meta"][4] - rng.uniform(1., 8.)
                point = z["corridor"][30+round(distance)]
                x += point[0]*math.cos(angle)-point[1]*math.sin(angle)
                y += point[0]*math.sin(angle)+point[1]*math.cos(angle)
                h += math.degrees(math.atan2(point[3], point[2]))
                opts[opts.index("--start")+1] = f"{x},{y},{h}"
                opts[opts.index("--start-speed")+1] = str(rng.uniform(0., 8.))
                seed, strip = int(z["seed"]), str(z["strip"])
                checked("train", dict(args=opts, strip=strip, name=strip))
            obs = source(pool, driver, opts, Path(folder)/str(index))
            if obs is None or not 0 < obs["corridor_meta"][4] <= 9:
                continue
            row = branch(pool, driver, teacher.search(obs, motion_model.K, seed))
            row.update(obs)
            row["expert"] = expert_targets(row, "stop")
            dest = args.out/f"train-{args.seed}-{count}.npz"
            with dest.open("xb") as stream:
                np.savez_compressed(stream, **row, bucket="stop", seed=seed, strip=strip,
                                    args=json.dumps(opts), offset=0.)
            count += 1
    print("close approaches", count)


def audit(folder, role):
    rows = {}
    required = {}
    for path in sorted(folder.glob(role+"-*.npz")):
        with np.load(path) as z:
            gap, distance = z["corridor_meta"][5:]
            if gap and 0 <= distance <= 250:
                item = required.setdefault(int(gap), dict(scenes=0, verified_experts=0, measured=0))
                item["scenes"] += 1
                if "entered" in z:
                    item["measured"] += 1
                    item["verified_experts"] += int((z["expert"] & z["entered"] & z["indicated"]).sum())
            group = rows.setdefault(str(z["bucket"]), [])
            group.append({k: z[k] for k in ("passed", "expert", "distance", "controls", "measured",
                                             "red", "collisions", "emergencies", "completed")})
    result = {}
    for key, samples in rows.items():
        data = {k: np.stack([x[k] for x in samples]) for k in samples[0]}
        a = data["controls"][:, :, :5, 1].mean(2)
        mask = data["expert"]
        dist = data["distance"][mask]
        launch = mask & (a > .3) & (data["distance"] > 6)
        result[key] = dict(n=len(samples), passed=int(data["passed"].sum()), expert=int(mask.sum()),
                           available=int(mask.any(1).sum()), positive=int((a[mask] > 0).sum()),
                           distance=np.percentile(dist, [10, 50, 90]).tolist() if len(dist) else [],
                           launch=int(launch.any(1).sum()), edge=int((data["measured"] > .05).sum()),
                           incomplete=int((~data["completed"]).sum()),
                           **{k: int((data[k] > 0).sum()) for k in ("red", "collisions", "emergencies")})
    result["required_exits"] = required
    return result


@torch.inference_mode()
def diagnose(args):
    """Keep indices fixed across learned, predicted and independently replayed outcomes."""
    from .policy_train import load, batch, labels
    torch.set_num_threads(1)
    files = sorted(args.out.glob("val-*.npz"))
    data = load(files, "val", short=True)
    model = policy_model.PolicyModel.from_checkpoint(torch.load(args.model, weights_only=True, map_location="cpu")).cuda().eval()
    if not model.short_horizon:
        raise ValueError("Expected a short-horizon checkpoint")
    rows, selected = [], {}
    for i in range(0, len(files), 8):
        x = batch(data, slice(i, i+8))
        y = model(x, value_weight=0., empty=True)
        oracle = policy_model.oracle_scores(y["features"])
        feasible = policy_model.predicted_safe(y["features"])
        _, off = motion_model.project(x["corridor"], y["paths"][:, :, -1, :2])
        accel = y["controls"][:, :, :5, 1].mean(2)
        for j, path in enumerate(files[i:i+8]):
            with np.load(path) as z:
                bucket, opts, initial = str(z["bucket"]), json.loads(str(z["args"])), float(z["offset"])
                strip = str(z["strip"])
                checked("train", dict(args=opts, strip=strip, name=strip))
            best = int(oracle[j].argmax()) if oracle[j].any() else -1
            raw = int(y["choice"][j])
            result = dict(scene=path.name, bucket=bucket, oracle=best, raw=raw, any_safe=bool(feasible[j].any()))
            if bucket == "exit":
                from .policy_driver import lane_lever
                corridor = x["corridor"][j].expand(motion_model.K, -1, -1)
                lever = lane_lever(y["paths"][j], corridor, corridor.new_zeros(motion_model.K))
                directed = lever == x["corridor_meta"][j, 5].sign()
                valid = directed & feasible[j]
                result.update(directed=bool(directed.any()), available=bool(valid.any()),
                              selected=bool(valid[raw]), oracle_exit=bool(best >= 0 and valid[best]))
            for key, k in (("oracle", best), ("raw", raw)):
                result[key+"_safe"] = bool(k >= 0 and feasible[j, k])
                result[key+"_accel"] = float(accel[j, k]) if k >= 0 else 0.
                result[key+"_offset"] = float(off[j, k]) if k >= 0 else None
                result[key+"_recovered"] = result[key+"_safe"] and abs(float(off[j, k])) < min(.3, abs(initial))
            rows.append(result)
            # First two per group plus the first predicted failure, independent of replay outcomes.
            subset = selected.setdefault(bucket, [])
            if len(subset) < 2 or (len(subset) == 2 and not result.get("selected", result["raw_safe"])):
                paths, u = y["paths"][j], y["controls"][j]
                angle = policy_model.rollout({k: v[j:j+1] for k, v in x.items()}, u[None])[1][0]
                feat = y["features"][j]
                candidates = [v.cpu().numpy() for v in (paths, u, angle, feat[:, 5], (~feasible[j]).float())]
                subset.append((result, opts, candidates, feat.cpu(), initial))
    driver = PolicyDriver(args.model, batch_size=motion_model.K, value_weight=0.)
    with TemporaryDirectory(dir=args.out) as folder, CityVec(motion_model.K+1) as pool:
        for samples_to_run in selected.values():
            for result, opts, candidates, feat, initial in samples_to_run:
                source(pool, driver, opts, Path(folder)/result["scene"])
                record = branch(pool, driver, candidates)
                safe = (record["completed"] & (record["measured"] <= .05) &
                        (record["collisions"] == 0) & (record["red"] == 0) & (record["emergencies"] == 0))
                if result["bucket"] == "exit":
                    result["plant_exits"] = int((record["entered"] & safe).sum())
                    result["raw_entered"] = bool((record["entered"] & safe)[result["raw"]])
                record["passed"] = safe
                city = {k: torch.as_tensor(record[k])[None] for k in
                        ("passed", "distance", "measured", "collisions", "red", "emergencies")}
                if result["bucket"] == "exit":
                    city["entered"] = torch.from_numpy(record["entered"])[None]
                feat[:, 10:14] = torch.from_numpy(record["ride"])
                _, quality = labels(city, feat[None])
                score = policy_model.driving_score(torch.tensor(safe)[None, :, None], quality)[0]
                result["plant"] = int(score.argmax()) if safe.any() else -1
                result["plant_safe_count"] = int(safe.sum())
                for key in ("oracle", "raw", "plant"):
                    k = result[key]
                    result[key+"_actual"] = bool(k >= 0 and safe[k])
                    if k >= 0:
                        result[key+"_distance"] = float(record["distance"][k])
                        result[key+"_edge"] = float(record["measured"][k])
                        result[key+"_returned"] = bool(safe[k] and abs(record["final_offset"][k]) < min(.3, abs(initial)))
    with args.diagnose.open("x") as f:
        json.dump(rows, f, allow_nan=False)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("model", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--role", choices=["train", "val"])
    p.add_argument("--seed", type=int, default=3271)
    p.add_argument("--count", type=int)
    p.add_argument("--diagnose", type=Path)
    p.add_argument("--audit", action="store_true")
    p.add_argument("--approach", type=int)
    p.add_argument("--anchors-from", type=Path, help="training starts for 16-way on-policy branches")
    p.add_argument("--traffic", action="store_true", help="collect injected training interactions")
    p.add_argument("--road-preview", type=float, help="reserve braking distance for this many seconds")
    p.add_argument("--lane-spread", type=float, help="in-lane offset in metres without an adjacent lane")
    p.add_argument("--exits", type=int)
    p.add_argument("--extra-exits", action="store_true", help="sample the additional validation roads")
    args = p.parse_args()
    if args.extra_exits and not (args.exits and args.role == "val"):
        p.error("--extra-exits requires --role val --exits N")
    if args.road_preview is not None and not (args.anchors_from and math.isfinite(args.road_preview)
                                               and args.road_preview >= 0):
        p.error("--road-preview requires --anchors-from and a nonnegative duration")
    if args.lane_spread is not None and not (args.anchors_from and 0 <= args.lane_spread <= .35):
        p.error("--lane-spread must be within the 0.35 m residual range and used with --anchors-from")
    if args.traffic or args.anchors_from:
        if args.role != "train" or not args.count or args.count < 0:
            p.error("--anchors-from requires --role train --count per-bucket")
        collect_anchors(args)
    elif args.exits and args.role:
        collect_exits(args)
    elif args.approach:
        approaches(args)
    elif args.diagnose:
        diagnose(args)
    elif args.audit:
        print(json.dumps({r: audit(args.out, r) for r in ("train", "val")}, indent=2))
    elif args.role and args.count:
        collect(args)
    else:
        p.error("Collection requires --role and --count")
