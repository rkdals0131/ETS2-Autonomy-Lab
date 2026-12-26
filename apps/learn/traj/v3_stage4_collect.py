"""기존 단일 트레일러 분기 자료를 읽어 학습 배열로 묶거나 점검한다."""
import argparse
from collections import Counter, deque
from itertools import combinations
import gzip
import json
from pathlib import Path
import sys

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from traj import v3_obs
from traj.branching import require_complete
from traj.splits import LEARN, REPO as REPO, check_split, reject_locked

ROOT = LEARN/"runs/v3-stage4/r1"
STYLES = ("yielding", "normal", "assertive")
MAX_BRANCHES = 6
SLOTS = 31  # Forecast.forecast queries the first 31 observation slots.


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
    for mode in ("pack", "audit"):
        command.add_argument("--"+mode, action="store_const", const=mode, dest="action")
    parser.add_argument("--root", type=Path, default=ROOT, help="Round directory for plans, drives, cache and audits")
    parser.add_argument("--role", required=True, choices=("train", "dev"))
    args = parser.parse_args()
    ROOT = args.root.resolve()
    if args.action == "audit":
        return 0 if audit(args.role) else 1
    pack(args.role, read_plan(args.role))


if __name__ == "__main__":
    sys.exit(main())
