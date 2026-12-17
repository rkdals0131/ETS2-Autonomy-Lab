"""Collect offline v3 lattice supervision from the frozen teacher, never train a policy."""
import argparse
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path

import numpy as np

from bev.bag_scene import Frame
from mppi import road
from . import road_teacher, scene as S, scorer, v3_obs

TRAIN = """s42-de-city-2500 s42-de-start s42-drive2-exit s42-drive3-city s42-drive4-rb s42-drive4-road1
s42-drive4-road2 s42-drive4-road3 s42-drive4-town s42-drive5-city s42-sd-koln s47-sd-origin
s51-han-10R s51-han-12S s51-mon-01L s51-mon-02R s56-berlin s56-bordeaux
s56-bremen s56-lille s57-hannover s57-montpellier s68-dresden s68-frankfurt""".split()
DEV = "s42-sd-dijon s47-sd-calais s56-erfurt s57-munchen s63-kassel".split()
RIGS = ("solo", "single", "double")
OUT = Path("apps/learn/runs/v3-collection-v2")


def assignments(world, result, controls):
    """Classify by realized lane and longitudinal request. Missing modes have no imitation target."""
    from mppi import road
    pf, st = world.pf, world.st
    progress, offset, *_ = road_teacher.project(pf, result.paths[:, 39, :2])
    i = np.rint((progress-pf.s[0])/road.STATION_M).astype(int).clip(0, len(pf.s)-1)
    lanes = np.stack((np.zeros_like(offset), st.left[i], st.right[i]), -1)
    side = np.nan_to_num(abs(lanes-offset[:, None]), nan=np.inf).argmin(-1)
    longitudinal = controls[:, :40, 1].mean(1)
    mode = 3*np.digitize(longitudinal, [-2., -.5, .25, .85])+side
    mode[result.paths[:, -1, 3] < .1] = 15
    # Each cell holds a local candidate index. Never copy the global winner to an absent cell.
    best = np.full(16, -1, np.int16)
    for k in np.unique(mode):
        pool = np.flatnonzero((mode == k) & (result.score > 0))
        if len(pool):
            best[k] = pool[result.score[pool].argmax()]
    return best, mode.astype(np.int8)


def diversity(safety, score):
    # Equal representation of available strata; keep the entire pool for rescoring.
    minimum = safety.min(-1)
    group = np.where(minimum >= 1., 0, np.where(minimum > .2, 1, 2)).astype(np.int8)
    ids = np.full((3, 8), -1, np.int16)
    for k, row in enumerate(ids):
        pool = np.flatnonzero(group == k)
        order = pool[np.argsort(score[pool], kind="stable")]
        n = min(len(row), len(pool))
        row[:n] = order[np.linspace(0, len(pool)-1, n, dtype=int)]
    return group, ids


def measured_future(scene, ids, future):
    """Join by object ID in the observation frame, leaving unobserved tail slots invalid."""
    frame = Frame(*scene["pose"])
    slots = {key: i for i, key in enumerate(ids[:31])}
    truth = np.zeros((31, 16, 2), np.float32)
    valid = np.zeros((31, 16), np.float32)
    condition = np.zeros((16, 4), np.float32)
    for later in future:
        step = (later["t"]-scene["t"])*2
        j = round(step)-1
        if not 0 <= j < 16 or abs(step-j-1) > .01:
            continue
        x, y, h = later["pose"]
        condition[j] = *frame.pt(x, y), frame.heading(h), later["ego"]["v"]
        for row in later["objects"]:
            if len(row) >= 9 and (i := slots.get(str(int(row[8])))) is not None:
                truth[i, j] = frame.pt(*road.to_world(later["pose"], row[:2])[0])
                valid[i, j] = 1
    return dict(wm_truth=truth, wm_valid=valid, wm_condition=condition)


class Writer:
    def __init__(self, folder, rig):
        self.folder = folder
        self.traffic = rig == "traffic" or rig.startswith("traffic-")
        self.rig = "single" if rig == "traffic" else rig.removeprefix("traffic-")
        self.measured = []
        self.history = deque(maxlen=21)
        self.plan = None
        self.rows = []
        self.chunk = 0

    def articulate(self, raw):
        """Keep the city tractor plant and propagate passive hitches from measured motion."""
        if raw.get("objects") and not self.traffic:
            raise ValueError("v3 collection is restricted to empty roads")
        if self.rig == "single":
            return raw
        ego = dict(raw["ego"], hitch=0.)
        if self.rig == "solo":
            ego.pop("trailer", None)
        else:
            from mppi.planner import warm_scenes
            if not self.history:
                link = warm_scenes()[6]["ego"]["trailer"]
            else:
                prev = self.history[-1]
                old = prev["ego"]["trailer"]
                frame = Frame(*prev["pose"])
                x, y, h = raw["pose"]
                step = np.array([[(*frame.pt(x, y), frame.heading(h))]])
                a, b = scorer._trailer_headings(step, prev["ego"]["hitch"], old["c_m"], old["l2_m"], old["second"])
                ego["hitch"] = float(S.wrap(step[0, 0, 2]-a[0, 0]))
                link = dict(old, second=dict(old["second"], hitch=float(S.wrap(a[0, 0]-b[0, 0]))))
            ego["trailer"] = link
        return dict(raw, ego=ego)

    def record(self, scene, world, controls, result, choice, answer, student_count=0):
        obs, ids = v3_obs.observe(scene, self.history, self.plan)
        if self.traffic:
            self.measured.append((scene, ids))
        self.history.append(scene)
        self.plan = scene, answer["traj"]
        best, mode = assignments(world, result, controls)
        group, sample = diversity(result.safety, result.score)
        if student_count:
            # The new candidates are included in full, not subsampled with the teacher pool.
            first = len(controls)-student_count
            obs["student"] = np.arange(first, len(controls), dtype=np.int16)
            _, sample = diversity(result.safety[:first], result.score[:first])
        flags = [bool(scene.get(k)) for k in ("lights", "curves", "junctions", "goal")]
        flags += [self.rig == "double", world.goal <= 200.]
        obs.update(t=scene["t"], pose=scene["pose"], flags=flags, winner=choice, anchor_best=best,
                   diverse=sample, count=len(controls))
        # Keep the teacher control convention (wheel angle rate, acceleration request).
        candidates = dict(controls=controls, paths=result.paths, safety=result.safety, quality=result.quality,
                          total_score=result.score, mode=mode, group=group)
        self.rows.append((obs, candidates))
        if len(self.rows) >= 64 and (not self.traffic or scene["t"]-self.rows[63][0]["t"] >= 7.999):
            self._save(64)

    def flush(self):
        while self.rows:
            self._save(min(len(self.rows), 64))

    def _save(self, n):
        frames, candidates = zip(*self.rows[:n])
        if self.traffic:
            for i, obs in enumerate(frames):
                scene, ids = self.measured[i]
                obs.update(measured_future(scene, ids, (s for s, _ in self.measured[i+1:])))
            del self.measured[:n]
        data = {k: np.stack([x[k] for x in frames]) for k in frames[0]}
        for key in candidates[0]:
            value = np.concatenate([x[key] for x in candidates])
            data[key] = value.astype(np.float32, copy=False) if value.dtype.kind == "f" else value
        data["offsets"] = np.r_[0, data.pop("count").cumsum()]
        if self.traffic:
            from .v3_road_data import pack_arrays
            packed, paths, commands = pack_arrays(data)
            packed.update(paths=paths, controls=commands, candidates=len(data["safety"]),
                          risky=(data["safety"][:, 0] < 1).sum())
            packed.update({k: data[k] for k in ("wm_truth", "wm_valid", "wm_condition")})
            data = packed
        save = np.savez_compressed if self.traffic else np.savez
        save(self.folder/f"grid-{self.chunk:04d}.npz", **data)
        self.chunk += 1
        del self.rows[:n]


def start_point(strip, part):
    start = strip["lane_starts"][0]
    if part == 0:
        return start
    points = json.loads(Path(strip["route"]).read_text(encoding="utf8")).get("polyline")
    if not points:
        return start
    xy = np.asarray(points)[:, :2]
    s = np.r_[0., np.linalg.norm(np.diff(xy, axis=0), axis=1).cumsum()]
    station = s[-1]*.4 if part == 1 else max(.55*s[-1], s[-1]-420)
    target = xy[np.searchsorted(s, station)]
    graph = json.loads(Path(strip["graph"]).read_text(encoding="utf8"))
    choices = []
    for lane in graph["lanes"]:
        if not lane.get("on_route") or lane["kind"] != "road" or len(lane["points"]) < 2:
            continue
        line = np.asarray(lane["points"])[:, :2]
        d = np.linalg.norm(line[:-1]-target, axis=1)
        i = d.argmin()
        dx, dy = line[i+1]-line[i]
        choices.append((d[i], [*line[i], math.degrees(math.atan2(dy, dx))]))
    return min(choices)[1] if choices else start


def plan(output, role, seconds):
    runs = []
    for i, name in enumerate(TRAIN if role == "train" else DEV):
        path = Path("apps/sim/out")/("maps-"+name[:3])/(name+".strip.json")
        strip = json.loads(path.read_text(encoding="utf8"))
        for j, rig in enumerate(RIGS):
            part = (i+j)%3
            start = start_point(strip, part)
            speed = (22, 30, 38)[(2*i+j)%3]
            shift = (-.45, 0., .45)[(i+2*j)%3]
            seed = (610000 if role == "train" else 620000)+i*3+j
            args = ["--graph", strip["graph"], "--map-name", name, "--route", strip["route"],
                    "--seed", str(seed), "--seconds", str(seconds), "--no-traffic", "--ets2-parity",
                    "--start", ",".join(map(str, start)), "--start-speed", str(speed), "--start-offset-m", str(shift),
                    "--sample-every", "0.1", "--set-speed", "90", "--overtake", "auto"]
            for key in ("junctions", "signals"):
                if strip.get(key):
                    args.extend(["--"+key, strip[key]])
            runs.append(dict(name=name+"-"+rig, strip=name, rig=rig, start_kmh=speed, offset_m=shift,
                             seed=seed, args=args, phase=1, policy="v3-teacher", dump=False,
                             mppi_args=f"--samples 2048 --collect-rig {rig}"))
            # The late start on this short branch reaches lane_end after 88 ticks.
            # Preserve that episode and complete the sampling budget from the entry.
            if name == "s51-mon-02R" and rig == "double" and seconds > 8.8:
                extra = args.copy()
                extra[extra.index("--start")+1] = ",".join(map(str, start_point(strip, 0)))
                extra[extra.index("--seconds")+1] = str(round(seconds-8.8, 1))
                runs.append(dict(runs[-1], name=name+"-double-entry", args=extra))
    output.mkdir(exist_ok=True, parents=True)
    (output/f"{role}.json").write_text(json.dumps(dict(runs=runs), indent=1), encoding="utf8")


def episode(folder):
    """Check persisted values and local supervision references, then aggregate this episode."""
    metrics = json.loads((folder/"metrics.json").read_text(encoding="utf8"))
    stats = Counter()
    for path in sorted(folder.glob("grid-*.npz")):
        with np.load(path) as f:
            data = dict(f)
        stats["bytes"] += path.stat().st_size
        for values in data.values():
            if values.dtype.kind == "f":
                stats["nan"] += int(np.isnan(values).sum())
                stats["inf"] += int(np.isinf(values).sum())
        stats["scenes"] += len(data["t"])
        stats["candidates"] += len(data["total_score"])
        stats["traffic"] += int(data["agents"][:, :, -1, 6].any(1).sum())
        stats["no_positive"] += int((data["anchor_best"] < 0).all(1).sum())
        for name, n in zip(("light", "curve", "junction", "goal", "double", "goal_200m"), data["flags"].sum(0)):
            stats[name] += int(n)
        for k, name in enumerate(("safe", "boundary", "violation")):
            stats[name] += int((data["group"] == k).sum())
            stats["sample_"+name] += int((data["diverse"][:, k] >= 0).sum())
        offsets = data["offsets"]
        if offsets[0] != 0 or offsets[-1] != len(data["total_score"]):
            raise ValueError(f"Candidate pool truncated in {path}")
        for key in ("anchor_best", "diverse", "winner"):
            idx = data[key].reshape(len(data["t"]), -1)
            if (idx >= np.diff(offsets)[:, None]).any():
                raise ValueError(f"Cross-scene target in {path}")
    if stats["scenes"] != metrics["policy"]["calls"] or not stats["scenes"]:
        raise ValueError(f"Incomplete collection: {folder}")
    return stats


def report(output, role):
    runs = json.loads((output/f"{role}.json").read_text(encoding="utf8"))["runs"]
    strips, rigs, total = Counter(), Counter(), Counter()
    missing = []
    allowed = TRAIN if role == "train" else DEV
    if any(r["strip"] not in allowed for r in runs):
        raise ValueError(f"Strip outside {role}")
    with ThreadPoolExecutor(max_workers=3) as pool:
        completed = []
        for run in runs:
            folder = output/role/run["name"]
            if not (folder/"metrics.json").exists():
                missing.append(run["name"])
            else:
                completed.append((run, pool.submit(episode, folder)))
        for run, task in completed:
            stats = task.result()
            total.update(stats)
            strips[run["strip"]] += stats["scenes"]
            rigs[run["rig"]] += stats["scenes"]
    result = dict(role=role, missing=missing, strips=strips, rigs=rigs, total=total)
    (output/f"{role}-stats.json").write_text(json.dumps(result, indent=2), encoding="utf8")
    print(json.dumps(result))
    if missing or total["nan"] or total["inf"] or total["traffic"]:
        raise SystemExit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=("train", "dev"))
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--seconds", type=int, default=42)
    parser.add_argument("--report", action="store_true")
    args = parser.parse_args()
    if args.report:
        report(args.output, args.role)
    else:
        plan(args.output, args.role, args.seconds)
