"""Stage 4A counterfactual data. Run from apps/learn with python -m traj.v3_stage4_collect.

--plan writes train and dev plans. --drive, --pack and --audit take --role train|dev.
The driver can run a single --episode from the plan. It never runs a held-out strip.
Observations and branch contacts both use the simulated single trailer.
"""
import argparse
from collections import Counter, deque
from contextlib import ExitStack
import gzip
from itertools import combinations
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

REPO = Path(__file__).resolve().parents[3]
LEARN = REPO/"apps/learn"
if not __package__:  # sim_city launches the policy as a script from the repository root.
    sys.path.insert(0, str(LEARN))

from traj import scene as scene_data, v3_collect, v3_obs

ROOT = LEARN/"runs/v3-stage4/r1"
MODEL = LEARN/"runs/v3-stage3-v3/r1_s3/best.pt"
LOCKED = ("s56-lyon", "s57-reims", "s63-stuttgart", "s68-hamburg", "s68-leipzig", "game-13")
STYLES = ("yielding", "normal", "assertive")
MAX_BRANCHES = 6
SLOTS = 31  # Forecast.forecast queries the first 31 observation slots.


def reject_locked(*paths):
    for value in paths:
        if any(name in str(value).lower() for name in LOCKED):
            raise ValueError(f"Locked strip in Stage 4 input: {value}")


def check_split(role, strip, *paths):
    reject_locked(strip, *paths)
    if strip not in (v3_collect.TRAIN if role == "train" else v3_collect.DEV):
        raise ValueError(f"{strip} outside {role}")


def plan(role, policy, seconds):
    runs = []
    train = role == "train"
    for i, name in enumerate(v3_collect.TRAIN if train else v3_collect.DEV):
        check_split(role, name)
        src = REPO/"apps/sim/out"/("maps-"+name[:3])/(name+".strip.json")
        strip = json.loads(src.read_text(encoding="utf8"))
        check_split(role, name, strip["graph"], strip["route"], strip.get("junctions"), strip.get("signals"))
        geometry = dict(strip, route=REPO/strip["route"], graph=REPO/strip["graph"])
        for j in range(3):
            style = "mixed" if train else STYLES[j]
            rig = "single"
            ep_policy = policy
            if policy == "mix":
                ep_policy = "v3-teacher" if train and j == 2 else "v3"
            episode = f"{name}-{style}-j{j}-{ep_policy}" if train else f"{name}-{style}-{ep_policy}"
            seed = 840000+i*3+j if train else 850000+i
            start = v3_collect.start_point(geometry, (i+j)%3 if train else 0)
            args = ["--graph", strip["graph"], "--route", strip["route"], "--map-name", name,
                    "--seed", str(seed), "--seconds", str(seconds), "--start", ",".join(map(str, start)),
                    "--start-speed", str((22, 30, 38)[(i+j)%3] if train else 30), "--set-speed", "90",
                    "--sample-every", "0.1", "--ets2-parity", "--overtake", "auto", "--max-standing-s", "120",
                    "--complete-prefabs", "--ai-style", style, "--density", "14", "--spawn-route", "480",
                    "--spawn-branch", "240", "--traffic-window", "220,300", "--ai-speed", "45"]
            for key in ("junctions", "signals"):
                if strip.get(key):
                    args.extend(["--"+key, strip[key]])
            runs.append(dict(name=episode, strip=name, seed=seed, rig=rig, style=style,
                             policy=ep_policy, model=str(MODEL), args=args))
    ROOT.mkdir(parents=True, exist_ok=True)
    with (ROOT/f"{role}.json").open("x", encoding="utf8") as stream:
        json.dump(dict(runs=runs), stream, indent=1)


def read_plan(role):
    rows = json.loads((ROOT/f"{role}.json").read_text(encoding="utf8"))["runs"]
    for row in rows:
        check_split(role, row["strip"], row["name"], row["model"], *row["args"])
        if row["rig"] != "single":
            raise ValueError(f"Stage 4 branches require a single trailer: {row['name']}")
        if Path(row["name"]).name != row["name"] or row["name"] in ("", ".", ".."):
            raise ValueError("Episode must be a single directory name")
        args = row["args"]
        if args[args.index("--map-name")+1] != row["strip"]:
            raise ValueError("Plan strip and simulator map disagree")
    return rows


def hotspot(scene):
    if not any(math.hypot(*o[:2]) <= 60 for o in scene.get("objects", ())):
        return False
    ego = scene["ego"]
    if ego.get("lever") or ego.get("lane_change", {}).get("state", "none") != "none":
        return True
    if any(j["d_m"] <= 60 and j.get("end_m", 0) >= 0 for j in scene.get("junctions", ())):
        return True
    if any(-15. <= o[0] <= 35. and 1.8 <= abs(o[1]) <= 6. for o in scene.get("objects", ())):
        return True
    # A neighbouring lane converging onto the current route can lack a junction conflict.
    route = scene["route"]
    if len(route) < 2:
        return False
    origin = scene_data.route_project([[0., 0.]], route)[0][0]
    for lane in scene.get("lanes", ()):
        if lane.get("rel") not in (-1, 1) or len(lane["pts"]) < 2:
            continue
        s, d, _ = scene_data.route_project(lane["pts"], route)
        s -= origin
        ahead = np.abs(d[(s >= 0) & (s <= 60)])
        if len(ahead) > 1 and ahead[0] > 2.5 and ahead[-1] < 2.:
            return True
    return False


def contrasts(world, result, student, teacher):
    """Keep different realised paths, even when the two policies prefer the same action."""
    from traj import road_teacher
    paths = result.paths
    s, d, *_ = road_teacher.project(world.pf, paths[..., :2])
    v = paths[..., 3]
    road_ok = (result.safety[:, 1:3] >= 1).all(1)
    advance = s[:, -1]-s[:, 0]
    choices = []

    def add(i):
        if all(np.linalg.norm(paths[i, :, :2]-paths[k, :, :2], axis=-1).max() > .5 for k in choices):
            choices.append(int(i))
            return True
        return False

    add(student)
    add(teacher)
    for score in (advance, -v[:, -1]-v.mean(1), -np.abs(v[:, 39]-.5*v[:, 0]),
                  np.abs(d[:, -1]-d[:, 0])):
        for i in np.argsort(-np.where(road_ok, score, -np.inf)):
            if not road_ok[i] or add(i):
                break
    for i in np.argsort(-result.score):
        if len(choices) == MAX_BRANCHES:
            break
        add(i)
    return choices


class Driver:
    """The selected controller drives. The other controller supplies contrasts only."""

    def __init__(self, row, folder):
        from mppi import planner
        from traj.v3_driver import V3Driver
        from traj.v3_teacher import Teacher
        self.rig = v3_collect.Writer(folder, "traffic-"+row["rig"])
        self.student = V3Driver(Path(row["model"]))
        self.student.capture()
        self.teacher = Teacher(planner.RoadMppi(planner.Config(samples=2048), device="cuda", seed=row["seed"]),
                               row["seed"])
        self.teacher.warm()
        self.drive_teacher = row["policy"] == "v3-teacher"
        self.last = -math.inf
        self.previous = None

    def solve(self, scene):
        from traj import v3_teacher
        from mppi import road
        hot = scene["t"]-self.last >= 2.-1e-6 and hotspot(scene)
        if self.drive_teacher or hot:
            if not self.drive_teacher:
                self.teacher.previous = self.previous  # Last executed plan, not the last hotspot.
            self.teacher.record = self.record if hot else None
            answer = self.teacher.solve(scene)
        if not self.drive_teacher:
            answer = self.student.solve(scene)
        extra = None
        if hot:
            if self.drive_teacher:
                obs, _ = v3_obs.observe(scene, self.rig.history, self.rig.plan)
                choice, _, _, _, commands = self.student.infer(obs)
            else:
                choice = self.student.last["choice"]
                commands = self.student.result["controls"][0].cpu().numpy()
            controls = np.concatenate((commands, self.pool))
            teacher = len(commands)+self.winner
            labels = v3_teacher.evaluate(self.teacher.decoder, scene, self.world, controls, self.previous)
            idx = contrasts(self.world, labels, choice, teacher)
            if len(idx) >= 4:
                self.last = scene["t"]
                times = np.broadcast_to((np.arange(80)+1)*.1, (len(idx), 80))
                answer["branches"] = np.concatenate((times[..., None], labels.paths[idx]), -1).tolist()
                extra = dict(controls=controls[idx].tolist(), safety=labels.safety[idx].tolist(),
                             quality=labels.quality[idx].tolist(), indices=idx,
                             student=int(choice), teacher=int(teacher))
        self.rig.history.append(scene)
        self.rig.plan = scene, answer["traj"]
        path = np.asarray(answer["traj"])
        xy = np.column_stack([np.interp((np.arange(80)+1)*.1, path[:, 0], col) for col in path[:, 1:3].T])
        self.previous = scene["t"], road.to_world(scene["pose"], xy)
        return answer, extra

    def record(self, scene, world, controls, result, choice, answer):
        self.world, self.pool, self.winner = world, controls, choice


def worker(row, folder):
    import torch
    torch.set_num_threads(1)
    with torch.inference_mode(), gzip.open(folder/"policy_scenes.jsonl.gz", "xt", encoding="utf8", compresslevel=1) as log:
        driver = Driver(row, folder)
        for line in sys.stdin:
            if not line.strip():
                continue
            try:
                scene = driver.rig.articulate(scene_data.finite_scene(json.loads(line)))
                answer, extra = driver.solve(scene)
                log.write(json.dumps(dict(scene=scene, answer=answer, cf=extra), allow_nan=False)+"\n")
                print(json.dumps(answer, allow_nan=False), flush=True)
            except Exception as exc:
                print(json.dumps({"policy_error": repr(exc)}), flush=True)
                raise
    print(f"peak_reserved_mib={torch.cuda.max_memory_reserved()/2**20:.2f}", file=sys.stderr)


def require_complete(folder):
    path = folder/"metrics.json"
    try:
        reason = json.loads(path.read_text(encoding="utf8")).get("end_reason")
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"Incomplete episode, preserving {folder}: {exc}") from exc
    if not reason or reason.startswith(("policy_error", "provider_error")):
        raise RuntimeError(f"Failed or incomplete episode, preserving {folder}: {reason}")


def stop_sim(proc):
    if proc.poll() is None:
        # Include the Python policy worker and its venv launcher.
        try:
            subprocess.run(["taskkill", "/PID", str(proc.pid), "/T", "/F"], capture_output=True)
        finally:
            if proc.poll() is None:
                proc.kill()
            proc.wait()


def drive(role, rows, episode, jobs=3):
    sys.path.insert(0, str(REPO/"apps/sim/python"))
    from city_batch import DEFAULT_GAME, DEFAULT_PROVIDER, _env
    from closed_loop import Providers, parity_args
    if jobs < 1:
        raise ValueError("--jobs must be positive")
    if episode:
        rows = [r for r in rows if r["name"] == episode]
        if not rows:
            raise ValueError(episode)
    out = ROOT/role
    todo = deque()
    for row in rows:
        folder = out/row["name"]
        if folder.exists():
            require_complete(folder)
        else:
            todo.append(row)
    if not todo:
        return
    env = dict(_env(), OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
    flags = getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)
    providers = Providers(str(DEFAULT_PROVIDER), DEFAULT_GAME, REPO, out, flags)
    active = {}
    try:
        while todo or active:
            while todo and len(active) < jobs:
                slot = next(i for i in range(jobs) if i not in active)
                row = todo.popleft()
                folder = out/row["name"]
                folder.mkdir(parents=True, exist_ok=False)
                command = subprocess.list2cmdline([sys.executable, "-B", str(Path(__file__).resolve()),
                                                  "--worker", "--root", str(ROOT), "--role", role, "--episode", row["name"]])
                cmd = [str(REPO/"apps/sim/build/sim_city.exe"), *parity_args(row["args"]), "--provider", str(DEFAULT_PROVIDER),
                       "--game", DEFAULT_GAME, "--provider-pipe", providers.pipe(slot), "--out", str(folder),
                       "--no-samples", "--traj-policy", command]
                with (folder/"sim.log").open("xb") as log:
                    proc = subprocess.Popen(cmd, cwd=REPO, env=env, creationflags=flags,
                                            stdout=log, stderr=subprocess.STDOUT)
                    active[slot] = proc, folder
            time.sleep(.25)
            for slot, (proc, folder) in list(active.items()):
                if proc.poll() is None:
                    continue
                del active[slot]
                if proc.returncode:
                    raise RuntimeError(f"sim_city exited {proc.returncode}, see {folder/'sim.log'}")
                require_complete(folder)
    finally:
        with ExitStack() as cleanup:
            cleanup.callback(providers.close)
            for proc, _ in active.values():
                cleanup.callback(stop_sim, proc)


def branch_records(folder):
    path = folder/"branches.jsonl"
    if not path.exists():
        path = path.with_suffix(".jsonl.gz")
        if not path.exists():  # No hotspot is a valid episode.
            return
    with (gzip.open if path.suffix == ".gz" else open)(path, "rt", encoding="utf8") as stream:
        for line in stream:
            yield json.loads(line)


def tracks(branch, slots):
    """ID join per 0.5 s, never by the changing order of the simulator vehicle vector."""
    frames = branch["frames"]
    if len(frames) != 16:
        raise ValueError("Expected the full 8 s branch horizon")
    values = np.zeros((SLOTS, 16, 6), np.float32)
    valid = np.zeros((SLOTS, 16), bool)
    for j, frame in enumerate(frames):
        for actor, *state in frame:
            i = slots.get(str(actor))
            if i is not None:
                values[i, j] = state
                valid[i, j] = True
    return values, valid


def pack_snapshot(scene, history, previous, answer, cf, snapshot):
    obs, ids = v3_obs.observe(scene, history, previous)
    slots = {key: i for i, key in enumerate(ids[:SLOTS])}
    candidates = snapshot["candidates"]
    n = len(candidates)
    if not 4 <= n <= MAX_BRANCHES or n != len(answer["branches"]) or n != len(cf["controls"]):
        raise ValueError("Candidate counts disagree")
    if not np.allclose(scene["pose"], snapshot["pose"], atol=1e-6, rtol=0):
        raise ValueError("Branch frame differs from the policy frame")
    # First two columns supervise Forecast. Keep yaw, v, a and for_ego for diagnostics.
    null, null_valid = tracks(snapshot["null"], slots)
    values = np.zeros((MAX_BRANCHES, SLOTS, 16, 6), np.float32)
    valid = np.zeros(values.shape[:-1], bool)
    for i, branch in enumerate(candidates):
        values[i], valid[i] = tracks(branch, slots)

    def pad(rows, dtype=np.float32):
        data = np.asarray(rows, dtype=dtype)
        if len(data) != n:
            raise ValueError("Unmatched branch labels")
        out = np.zeros((MAX_BRANCHES, *data.shape[1:]), dtype)
        out[:n] = data
        return out

    actor_ids = np.zeros(SLOTS, np.uint64)
    actor_ids[:len(slots)] = [int(key) for key in slots]
    paths = pad(answer["branches"])[..., 1:5]
    data = dict(obs, t=scene["t"], pose=scene["pose"], actor_ids=actor_ids,
                present=np.arange(MAX_BRANCHES) < n, paths=paths, controls=pad(cf["controls"]),
                wm_condition=paths[:, 4::5], wm_truth=values[..., :2], wm_valid=valid,
                wm_state=values[..., 2:], null_truth=null[..., :2], null_valid=null_valid,
                null_state=null[..., 2:], teacher_safety=pad(cf["safety"]),
                teacher_quality=pad(cf["quality"]), candidate_index=pad(cf["indices"], np.int32),
                student_index=cf["student"], teacher_index=cf["teacher"])
    for key in ("collision", "min_sep_m", "first_col_s", "induced_decel", "courtesy"):
        data["min_sep" if key == "min_sep_m" else key] = pad(
            [b[key] for b in candidates], bool if key == "collision" else np.float32)
    return data


def snapshots(folder):
    history = deque(maxlen=21)
    previous = None
    branches = branch_records(folder)
    with gzip.open(folder/"policy_scenes.jsonl.gz", "rt", encoding="utf8") as stream:
        for line in stream:
            row = json.loads(line)
            scene, answer = row["scene"], row["answer"]
            if "branches" in answer:
                snapshot = next(branches, None)
                if snapshot is None or round(100*snapshot["t"]) != round(100*scene["t"]):
                    raise ValueError(f"Missing or out-of-order branch at {folder} {scene['t']}")
                yield pack_snapshot(scene, history, previous, answer, row["cf"], snapshot)
            history.append(scene)
            previous = scene, answer["traj"]
    if next(branches, None) is not None:
        raise ValueError(f"Unmatched branch in {folder}")


def pack(role, rows):
    dest = ROOT/"cache"/f"{role}_cf"
    dest.mkdir(parents=True, exist_ok=True)
    for row in rows:
        folder = ROOT/role/row["name"]
        require_complete(folder)
        batch = []
        count = 0
        for sample in snapshots(folder):
            batch.append(sample)
            if len(batch) == 32:
                save_shard(dest, row, count, batch)
                batch.clear()
                count += 1
        if batch:
            save_shard(dest, row, count, batch)


def save_shard(dest, row, count, batch):
    arrays = {k: np.stack([sample[k] for sample in batch]) for k in batch[0]}
    # Episode metadata stays outside SHAPES and is never added to a policy scene.
    path = dest/f"{row['name']}-{count:04d}.npz"
    with path.open("xb") as f:
        np.savez_compressed(f, **arrays, strip=row["strip"], seed=row["seed"], rig=row["rig"],
                            ai_style=row["style"], policy=row["policy"])


def audit(role):
    """Count unordered candidate pairs once per snapshot, excluding padding and missing tracks."""
    episodes = {(r["strip"], r["style"], r["rig"], r["seed"], r["policy"]) for r in read_plan(role)}
    counts = Counter(snapshots=0, branches=0, pairs=0, responsive=0, collision_pairs=0,
                     low_courtesy=0, courtesy_zero=0, courtesy_one=0, nonfinite=0, locked=0)
    styles = Counter()
    for path in sorted((ROOT/"cache"/f"{role}_cf").glob("*.npz")):
        reject_locked(path)
        with np.load(path, allow_pickle=False) as f:
            check_split(role, str(f["strip"]))
            data = dict(f)
        episode = tuple(data[k].item() for k in ("strip", "ai_style", "rig", "seed", "policy"))
        if episode not in episodes:
            raise ValueError(f"Shard outside the {role} plan: {path}")
        counts["nonfinite"] += sum(int((~np.isfinite(v)).sum()) for v in data.values() if v.dtype.kind == "f")
        present = data["present"]
        counts["snapshots"] += len(present)
        styles[str(data["ai_style"])] += len(present)
        court = data["courtesy"][present]
        counts["branches"] += len(court)
        counts["low_courtesy"] += int((court < .8).sum())
        counts["courtesy_zero"] += int((court == 0).sum())
        counts["courtesy_one"] += int((court == 1).sum())
        for i, j in combinations(range(present.shape[1]), 2):
            pair = present[:, i] & present[:, j]
            valid = data["wm_valid"][:, i] & data["wm_valid"][:, j]
            delta = data["wm_truth"][:, i]-data["wm_truth"][:, j]
            shift = np.where(valid, np.linalg.norm(delta, axis=-1), 0.).max((1, 2))
            decel = np.abs(data["induced_decel"][:, i]-data["induced_decel"][:, j])
            counts["pairs"] += int(pair.sum())
            counts["responsive"] += int((pair & ((shift >= 2.) | (decel >= .8))).sum())
            counts["collision_pairs"] += int((pair & (data["collision"][:, i] != data["collision"][:, j])).sum())
    rate = counts["responsive"]/max(counts["pairs"], 1)
    low = counts["low_courtesy"]/max(counts["branches"], 1)
    min_pairs = 5000 if role == "train" else 800
    min_col = 500 if role == "train" else 80
    passed = (counts["pairs"] >= min_pairs and rate >= .30 and low >= .15 and counts["collision_pairs"] >= min_col
              and not counts["nonfinite"] and not counts["locked"])
    report = dict(role=role, counts=counts, snapshots_by_style=styles, response_rate=rate,
                  low_courtesy_rate=low, passed=passed)
    text = json.dumps(report, indent=2, allow_nan=False)
    (ROOT/f"{role}-audit.json").write_text(text, encoding="utf8")
    print(text)
    return passed


def main():
    global ROOT
    parser = argparse.ArgumentParser(description=__doc__)
    command = parser.add_mutually_exclusive_group(required=True)
    for mode in ("plan", "drive", "pack", "audit"):
        command.add_argument("--"+mode, action="store_const", const=mode, dest="action")
    command.add_argument("--worker", action="store_const", const="worker", dest="action", help=argparse.SUPPRESS)
    parser.add_argument("--root", type=Path, default=ROOT, help="Round directory for plans, drives, cache and audits")
    parser.add_argument("--role", choices=("train", "dev"))
    parser.add_argument("--policy", choices=("mix", "v3", "v3-teacher"), default="mix")
    parser.add_argument("--seconds", type=float, default=180.)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--episode")
    args = parser.parse_args()
    ROOT = args.root.resolve()
    if args.action == "plan":
        for role in ([args.role] if args.role else ("train", "dev")):
            plan(role, args.policy, args.seconds)
        return
    if not args.role:
        parser.error("--role train or --role dev is required")
    if args.action == "audit":
        return 0 if audit(args.role) else 1
    rows = read_plan(args.role)
    if args.action == "drive":
        drive(args.role, rows, args.episode, args.jobs)
    elif args.action == "worker":
        row = next(r for r in rows if r["name"] == args.episode)
        worker(row, ROOT/args.role/row["name"])
    else:
        pack(args.role, rows)


if __name__ == "__main__":
    sys.exit(main())
