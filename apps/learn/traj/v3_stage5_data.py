"""8초 계획이 끝난 뒤 실제로 주행한 30초를 이용해 종단 가치를 학습할 자료를 만든다."""

from collections import Counter, deque
import argparse
from concurrent.futures import ProcessPoolExecutor
import gzip
import json

import numpy as np

from . import v3_obs, v3_stage4_collect as cf
from .v3_road_data import safety_legal
from mppi import dynamics
from .branching import Outcome, loop, read, require_complete, sample, waiting
from .splits import checked

ROOT = cf.LEARN / "runs/v3-stage5"
BUCKETS = ("start", "lane", "multi_exit", "oscillation", "turn", "merge")
CACHE_ROOT = ROOT / "5b"
PAIR_ROOT = CACHE_ROOT / "pairs"


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)


def sources(role):
    # Filter both returns and pairs before reading old traces without road_end.
    # This only selects learning examples. Evaluation plans remain unchanged.
    from map_sanity import check_run
    for row, folder in recorded_runs(role):
        report = check_run(row)
        if report["ok"]:
            yield row, folder
        else:
            print("학습 자료 제외", row["name"], report["counts"], flush=True)


def recorded_runs(role):
    for row in cf.read_plan(role):
        yield row, cf.ROOT / role / row["name"]
    folder = ROOT if role == "train" else ROOT / "baseline-e5"
    for group in ["train"] if role == "train" else ["traffic-raw", "empty-raw"]:
        for r in read(folder / (group + ".json"))["runs"]:
            yield checked(role, r), folder / group / r["name"]


def records(folder):
    with gzip.open(folder / "policy_scenes.jsonl.gz", "rt", encoding="utf8") as f:
        for line in f:
            yield json.loads(line)


def command(scene, answer):
    u = answer["controls"]
    angle = np.asarray(u["steer"][:80]) * dynamics.WHEEL_PER_APPLIED
    return np.column_stack((np.diff(angle, prepend=scene["ego"]["steer"]) / u["dt"], u["accel"][:80]))


def stream_a(role, row, folder):
    out = CACHE_ROOT / "cache" / role / "returns" / (row["name"] + ".npz")
    if out.exists():
        return
    samples, batch = [], []
    history = deque(maxlen=21)
    prev = None
    for i, rec in enumerate(records(folder)):
        scene, ans = rec["scene"], rec["answer"]
        samples.append(sample(scene))
        if i % 10 == 0:
            obs, _ = v3_obs.observe(scene, history, prev)
            path = np.array(ans["traj"])
            xyhv = np.stack([np.interp(np.arange(1, 81) * 0.1, path[:, 0], z) for z in path[:, 1:5].T], -1)
            batch.append(
                dict(
                    **obs,
                    paths=xyhv.astype("f"),
                    controls=command(scene, ans).astype("f"),
                    t=scene["t"],
                    red_wait=waiting(scene) and scene["ego"]["v"] < 0.5 and scene["stop"]["reason"] == 1,
                )
            )
        history.append(scene)
        prev = scene, ans["traj"]
    result = Outcome(row, folder, samples)
    kept = []
    for item in batch:
        if item["t"] + 8 >= result.end:
            break
        value, why = result.post(item["t"])
        if value is not None:
            kept.append(dict(item, value=value, reason=why))
    if kept:
        out.parent.mkdir(parents=True, exist_ok=True)
        with out.open("xb") as f:
            np.savez_compressed(f, **{k: np.stack([item[k] for item in kept]) for k in kept[0]})
    print(role, row["name"], len(kept), flush=True)


def pair_values(role, case, source, *, origin=None, group="branches"):
    row = case["row"]

    def load_prefix():
        path = origin if origin is not None else next(p for r, p in sources(role) if r["name"] == row["name"])
        return loop.episode(path)

    returns, reasons = [], []
    for k in (0, 1):
        folder = source / group / role / f"{row['name']}-{case['index']}-{k}"
        with (folder / "post.jsonl").open() as f:
            samples = list(map(json.loads, f))
        if not samples:
            require_complete(folder)
            print(f"8초 이후 표본 없음 {folder}", flush=True)
            return None
        result = Outcome(row, folder, samples, branch_start=case["t"], load_prefix=load_prefix)
        value, reason = result.post(case["t"])
        if result.end < case["t"] + 8.0 - 1e-6 or value is None:
            print(f"8초 뒤 수익을 관측하지 못함 {folder} {result.reason}", flush=True)
            return None
        returns.append(value)
        reasons.append(reason)
    return returns, reasons


def pack_pair(role, case, source=PAIR_ROOT, *, origin=None):
    row = checked(role, case["row"])
    src = source / "cases" / role / row["name"] / f"{case['index']}.npz"
    out = source / "cache" / role / "pairs" / (row["name"] + f"-{case['index']}.npz")
    if out.exists():
        return True
    result = pair_values(role, case, source, origin=origin)
    if result is None:
        return False
    returns, reasons = result
    out.parent.mkdir(parents=True, exist_ok=True)
    with np.load(src) as z, out.open("xb") as f:
        terms = np.column_stack((z["safety"], z["quality"], returns))
        np.savez_compressed(f, **z, terms=terms, value=returns, reason=reasons, kind=case["kind"], t=case["t"])
    return True


def audit(role, pair_root=PAIR_ROOT):
    import torch
    from .v3 import terminal_features

    cache = CACHE_ROOT / "cache" / role
    pairs = read(pair_root / f"{role}-observed.json")
    sources_by_name = {row["name"]: row for row, _ in sources(role)}
    samples, bad, red = 0, 0, []
    distribution = Counter()
    values, reasons, terminal = [], [], []
    gaps = {k: [] for k in BUCKETS}
    for row in sources_by_name.values():
        path = cache / "returns" / (row["name"] + ".npz")
        if not path.exists():
            raise FileNotFoundError(path)
        with np.load(path) as z:
            samples += len(z["value"])
            red.extend(z["value"][z["red_wait"]].tolist())
            distribution.update(z["reason"].tolist())
            values.append(z["value"])
            reasons.append(z["reason"])
            o = {key: torch.from_numpy(z[key]) for key in ("corridor", "corridor_meta")}
            paths = torch.from_numpy(z["paths"])[:, None]
            terminal.append(terminal_features(o, paths)[:, 0].numpy())
            for a in z.values():
                if a.dtype.kind == "f":
                    bad += int((~np.isfinite(a)).sum())
    for case in pairs:
        row = checked(role, case["row"])
        path = pair_root / "cache" / role / "pairs" / f"{row['name']}-{case['index']}.npz"
        with np.load(path) as z:
            if not safety_legal(z["safety"]).all():
                raise ValueError(f"안전 기준을 충족하지 않는 후보 {path}")
            a, b = z["value"]
            gaps[case["kind"]].append(float(a - b))
            for item in z.values():
                if item.dtype.kind == "f":
                    bad += int((~np.isfinite(item)).sum())
    significant = sum(abs(v) >= 0.15 for values in gaps.values() for v in values)
    diff = {k: float(np.mean(v)) if v else None for k, v in gaps.items()}
    y, why = np.concatenate(values), np.concatenate(reasons)
    terms = np.concatenate(terminal)
    corr = {name: float(np.corrcoef(x, y)[0, 1]) if x.std() and y.std() else None
            for name, x in zip(("v_end_ratio", "lane_end_risk", "end_on_route", "ahead_own_frac"), terms.T)}
    def mean(mask):
        return float(y[mask].mean()) if mask.any() else None
    driving = mean(why == "driving")
    stuck = mean(np.isin(why, ("standing", "stalled")))
    lane_end = mean(why == "lane_end")
    start = np.asarray(gaps["start"])
    wins = float((start > 0).mean()) if start.size else 0.
    distinct = float((np.abs(start) >= .15).mean()) if start.size else 0.
    target = (20000, 220, 60) if role == "train" else (4000, 50, 15)
    passed = (
        samples >= target[0]
        and len(pairs) >= target[1]
        and not bad
        and start.size >= target[2] and diff["start"] >= .18 and wins >= .8 and distinct >= .5
        and driving is not None and stuck is not None and driving-stuck >= .30
        and lane_end is not None and lane_end <= .15 and bool(red) and np.mean(red) > .20
        and all(corr[k] is not None for k in ("v_end_ratio","lane_end_risk"))
        and corr["v_end_ratio"] > .15 and corr["lane_end_risk"] < 0
    )
    return dict(
        role=role,
        episodes=len(sources_by_name),
        frames=samples,
        reasons=dict(distribution),
        pairs=len(pairs),
        types={k: len(v) for k, v in gaps.items()},
        mean_delta=diff,
        start_win_rate=wins, start_significant_rate=distinct,
        driving_mean=driving, stuck_mean=stuck, lane_end_mean=lane_end, correlations=corr,
        significant=significant,
        rate=significant / max(1, len(pairs)),
        nonfinite=bad,
        locked=0,
        red_wait_n=len(red),
        red_wait_mean=float(np.mean(red)) if red else None,
        red_wait_zero=red.count(0.0),
        passed=bool(passed),
    )


def pack_return(args):
    stream_a(*args)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=["returns", "audit"])
    parser.add_argument("--role", choices=["train", "dev"], default="train")
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    if args.task == "returns":
        with ProcessPoolExecutor(args.jobs) as pool:
            list(pool.map(pack_return, ((args.role, row, folder) for row, folder in sources(args.role))))
    else:
        result = audit(args.role)
        save(CACHE_ROOT / f"{args.role}-audit.json", result)
        print(result)
        if not result["passed"]:
            raise SystemExit(1)
