"""Milestone 1: sample only extracted, disjoint road strips and verify empty-road branches."""
import argparse
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import torch

from . import v3, v4, v4_teacher as teacher
from .v3_obs import views
from .v3_stage5_branches import CityVec, V3Driver
from .v3_stage5_data import checked

TRAIN = ("s42-de-city-2500", "s42-de-start", "s42-drive2-exit", "s42-drive3-city",
         "s42-drive4-rb", "s42-drive4-road1", "s42-drive4-road2", "s42-drive4-road3",
         "s42-drive4-town", "s42-sd-koln", "s57-hannover", "s51-han-10R")
VAL = ("s42-drive5-city", "s51-mon-01L", "s56-bremen")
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
    pool.configure(v3.K, [*args, "--out", str(root)], hybrid=False)
    if not pool.step_until_policy(slots=[v3.K]):
        return None
    driver.pack(pool)
    return views(driver.rows[0].copy())


def branch(pool, driver, candidates):
    s = v3.K
    result = teacher.execute(pool, driver, s, range(s), None, 0., pool.scene(s), pool.state(s), candidates)
    result.pop("frames")
    return result


def collect(args):
    torch.set_num_threads(1)
    names = TRAIN if args.role == "train" else VAL
    rng = np.random.default_rng(args.seed)
    driver = V3Driver(args.model, batch_size=v3.K)
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    strips = [strip_data(n) for n in names]
    lanes = [samples(z) for z in strips]
    counts = np.zeros((len(names), len(QUOTA)), int)
    with TemporaryDirectory(dir=out) as folder, CityVec(v3.K+1, threads=6) as pool:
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
                candidates = teacher.search(obs, v3.K, seed)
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
    driver = V3Driver(args.model, batch_size=v3.K)
    count = 0
    with TemporaryDirectory(dir=args.out) as folder, CityVec(v3.K+1) as pool:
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
            row = branch(pool, driver, teacher.search(obs, v3.K, seed))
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
    for path in sorted(folder.glob(role+"-*.npz")):
        with np.load(path) as z:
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
    return result


@torch.inference_mode()
def diagnose(args):
    """Keep indices fixed across learned, predicted and independently replayed outcomes."""
    from .v4_train import load, batch, labels
    torch.set_num_threads(1)
    files = sorted(args.out.glob("val-*.npz"))
    data = load(files, "val", short=True)
    model = v4.V4.from_checkpoint(torch.load(args.model, weights_only=True, map_location="cpu")).cuda().eval()
    if not model.milestone_one:
        raise ValueError("Expected a milestone 1 checkpoint")
    rows, selected = [], {}
    for i in range(0, len(files), 8):
        x = batch(data, slice(i, i+8))
        y = model(x, value_weight=0., empty=True)
        oracle = v4.oracle_scores(y["features"])
        feasible = v4.predicted_safe(y["features"])
        _, off = v3.project(x["corridor"], y["paths"][:, :, -1, :2])
        accel = y["controls"][:, :, :5, 1].mean(2)
        for j, path in enumerate(files[i:i+8]):
            with np.load(path) as z:
                bucket, opts, initial = str(z["bucket"]), json.loads(str(z["args"])), float(z["offset"])
                strip = str(z["strip"])
                checked("train", dict(args=opts, strip=strip, name=strip))
            best = int(oracle[j].argmax()) if oracle[j].any() else -1
            raw = int(y["choice"][j])
            result = dict(scene=path.name, bucket=bucket, oracle=best, raw=raw, any_safe=bool(feasible[j].any()))
            for key, k in (("oracle", best), ("raw", raw)):
                result[key+"_safe"] = bool(k >= 0 and feasible[j, k])
                result[key+"_accel"] = float(accel[j, k]) if k >= 0 else 0.
                result[key+"_offset"] = float(off[j, k]) if k >= 0 else None
                result[key+"_recovered"] = result[key+"_safe"] and abs(float(off[j, k])) < min(.3, abs(initial))
            rows.append(result)
            # First two per group plus the first predicted failure, independent of replay outcomes.
            subset = selected.setdefault(bucket, [])
            if len(subset) < 2 or (len(subset) == 2 and not result["raw_safe"]):
                paths, u = y["paths"][j], y["controls"][j]
                angle = v4.rollout({k: v[j:j+1] for k, v in x.items()}, u[None])[1][0]
                feat = y["features"][j]
                candidates = [v.cpu().numpy() for v in (paths, u, angle, feat[:, 5], (~feasible[j]).float())]
                subset.append((result, opts, candidates, feat.cpu(), initial))
    driver = V3Driver(args.model, batch_size=v3.K, value_weight=0.)
    with TemporaryDirectory(dir=args.out) as folder, CityVec(v3.K+1) as pool:
        for samples_to_run in selected.values():
            for result, opts, candidates, feat, initial in samples_to_run:
                source(pool, driver, opts, Path(folder)/result["scene"])
                record = branch(pool, driver, candidates)
                safe = (record["completed"] & (record["measured"] <= .05) &
                        (record["collisions"] == 0) & (record["red"] == 0) & (record["emergencies"] == 0))
                record["passed"] = safe
                city = {k: torch.as_tensor(record[k])[None] for k in
                        ("passed", "distance", "measured", "collisions", "red", "emergencies")}
                feat[:, 10:14] = torch.from_numpy(record["ride"])
                _, quality = labels(city, feat[None])
                score = v4.driving_score(torch.tensor(safe)[None, :, None], quality)[0]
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
    args = p.parse_args()
    if args.approach:
        approaches(args)
    elif args.diagnose:
        diagnose(args)
    elif args.audit:
        print(json.dumps({r: audit(args.out, r) for r in ("train", "val")}, indent=2))
    elif args.role and args.count:
        collect(args)
    else:
        p.error("Collection requires --role and --count")
