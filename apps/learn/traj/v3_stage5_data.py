"""8초 계획이 끝난 뒤 실제로 주행한 30초를 이용해 종단 가치를 학습할 자료를 만든다."""

from collections import Counter, deque
import argparse
from concurrent.futures import ProcessPoolExecutor
import gzip
import json
from pathlib import Path
import sys

import numpy as np

from . import v3_obs, v3_stage4_collect as cf
from .v3_road_data import safety_legal
from mppi import planner

ROOT = cf.LEARN / "runs/v3-stage5"
BUCKETS = ("start", "lane", "multi_exit", "oscillation", "turn", "merge")
CACHE_ROOT = ROOT / "5b"
PAIR_ROOT = CACHE_ROOT / "pairs"
sys.path.insert(0, str(cf.REPO / "apps/sim/python"))
import closed_loop as loop


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)


def checked(role, row):
    args = row["args"]
    cf.check_split(role, row["strip"], row["name"], *args, row.get("model"))
    if Path(row["name"]).name != row["name"] or args[args.index("--map-name") + 1] != row["strip"]:
        raise ValueError(row["name"])
    return row


def plan(parent, seconds):
    """각 학습 경로에서 두 정책이 두 조건씩 맡는다."""
    rows = []
    train = cf.read_plan("train")
    # 각 경로 네 조건에 첫 경로의 두 번째 출발점 네 조건을 더해 새 주행 100편을 구성한다.
    for i, src in enumerate(train[::3] + train[1:2]):
        for j, style in enumerate(("yielding", "normal", "assertive", "empty")):
            policy = "mppi" if (i + j) % 2 else "v3"
            seed = 950000 + i * 4 + j
            args = src["args"].copy()
            for option, val in [
                ("--seconds", seconds),
                ("--seed", seed),
                ("--density", 10),
                ("--spawn-route", 360),
                ("--spawn-branch", 160),
                ("--ai-style", style if style != "empty" else "normal"),
            ]:
                args[args.index(option) + 1] = str(val)
            if style == "empty":
                args.append("--no-traffic")
            args = loop.parity_args(args)
            base = f"{src['strip']}-{style}-{seed}"
            rows.append(
                checked(
                    "train",
                    dict(
                        src,
                        name=base + "__" + policy,
                        base=base,
                        style=style,
                        args=args,
                        seed=seed,
                        policy=policy,
                        phase=1,
                        dump=True,
                        route_kind="own",
                        model=str(parent.resolve()) if policy == "v3" else None,
                        neural_args="--samples 2048" if policy == "mppi" else "",
                    ),
                )
            )
    save(ROOT / "train.json", dict(runs=sorted(rows, key=lambda r: r["policy"])))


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


def waiting(scene):
    stop = scene.get("stop") or {}
    return stop.get("reason") in (1, 2, 3, 4, 5, 6) and 0 <= stop.get("distance_m", -1) <= 12


def closed_road(scene):
    """A stop next to a physical road end cannot supervise an unobstructed restart."""
    end = scene.get("road_end") or {}
    return end.get("reason") in ("player_blocked", "road_end", "lane_end") and end["distance_m"] <= 30


def sample(scene):
    ego = scene["ego"]
    cap = min((v for v in (ego.get("set_speed"), ego.get("speed_limit")) if v and v > 0), default=25.0)
    road = scene["route"]
    tangent = np.subtract(road[1][:2], road[0][:2]) if len(road) > 1 else (1.0, 0.0)
    heading = scene["pose"][2] + np.arctan2(tangent[1], tangent[0])
    return (scene["t"], *scene["pose"][:2], heading, cap, waiting(scene), ego["v"], closed_road(scene))


class Outcome:
    def __init__(self, row, folder, samples, *, branch=None, origin=None):
        cf.require_complete(folder)
        m = read(folder / "metrics.json")
        self.end, self.reason = m["sim_s"], m["end_reason"]
        if self.reason == "arrived":
            trace = loop.episode(folder)
            # 메모리에서 분기한 주행은 분기 이후만 기록한다. GPS 진행률의 시작점은
            # 원주행과 같아야 하므로 도착한 경우에만 앞 구간을 이어 붙인다.
            if branch is not None:
                role, t = branch
                if t > 0 and trace[0, 0] > t:
                    if origin is None:
                        origin = next(p for r, p in sources(role) if r["name"] == row["name"])
                    parent = loop.episode(origin)
                    trace = np.concatenate((parent[parent[:, 0] <= t], trace))
            route = cf.REPO / row["args"][row["args"].index("--route") + 1]
            line = read(route).get("polyline")
            if not line or not m.get("goal_xy"):
                # C1 지도만으로 생성한 경로에서는 GPS 도착 보상을 주지 않는다.
                self.reason = "unverified_arrival"
            else:
                progress = loop.route_alignment(trace[:, -2:], np.asarray(line)[:, :2], m["goal_xy"])
                if not loop.gps_finish(trace, m["goal_xy"], progress, m.get("rig")):
                    self.reason = "off_goal"
        self.violations = [
            x["t"]
            for x in map(json.loads, (folder / "decisions.jsonl").read_text().splitlines())
            if x.get("event") == "red light crossed"
        ]
        self.brakes = [e["t"][0] for e in m["ai_for_ego"]["list"] if e["max_decel_mps2"] > 3.0]
        path = folder / "episode.jsonl.gz"
        with gzip.open(path, "rt") if path.exists() else (folder / "episode.jsonl").open() as f:
            self.emergency = []
            active = False
            for x in map(json.loads, f):
                if x["acc"][0] == 6 and not active:
                    self.emergency.append(x["t"])
                active = x["acc"][0] == 6
        rows = np.asarray(samples)
        # Older post traces have seven columns, with no evidence of physical closure.
        self.closed = rows[:, 7].astype(bool) if rows.shape[1] == 8 else np.zeros(len(rows), bool)
        self.t, x, y, h, cap, wait, v = rows[:, :7].T
        dx, dy = np.diff(x), np.diff(y)
        self.dist = np.r_[0.0, np.cumsum(np.hypot(dx, dy))]
        self.progress = dx * np.cos(h[:-1]) + dy * np.sin(h[:-1])
        self.possible = np.minimum(cap[:-1], 13.9) * np.diff(self.t)
        self.wait = wait.astype(bool)
        self.stopped = self.wait & (v < 0.5)

    def post(self, t):
        start, end = t + 8.0, min(t + 38.0, self.end)
        terminal = end >= self.end - 1e-6
        if any(start - 1e-6 <= u <= end + 1e-6 for u in self.violations) or (
            terminal and self.reason in ("collision", "left_strip", "lane_departure")
        ):
            return 0.0, "violation"
        i, j = np.searchsorted(self.t, [start - 1e-6, end + 1e-6])
        if terminal and self.reason in ("standing", "lane_end") and self.closed[i:j].any():
            return None, "blocked_road"
        if terminal and self.reason == "lane_end":
            distance = self.dist[-1] - self.dist[min(i, len(self.t) - 1)]
            return 0.1 * min(distance / 100.0, 1.0), "lane_end"
        if terminal and self.reason == "standing":
            return 0.15, "standing"
        if j - i > 150:
            waits = np.r_[0, self.wait[i:j].cumsum()]
            if (
                (self.dist[i + 150 : j] - self.dist[i : j - 150] < 3.0) & (waits[151:] == waits[:-151])
            ).any():
                if self.closed[i:j].any():
                    return None, "blocked_road"
                return 0.15, "stalled"
        acc, brakes = (sum(start <= u <= end for u in group) for group in (self.emergency, self.brakes))
        if terminal and self.reason == "arrived":
            return float(np.clip(0.95 - 0.10 * acc - 0.03 * brakes, 0.50, 1.0)), "arrived"
        if j - i < 2:
            return None, "no_future"
        denom = max(float(self.possible[i : j - 1].sum()), 30.)
        ratio = np.clip(self.progress[i : j - 1].sum() / denom, 0., 1.)
        return float((0.15 + 0.8 * ratio) * np.exp(-0.2 * acc - 0.08 * brakes)), "waiting" if self.stopped[
            i:j
        ].any() else "driving"


def command(scene, answer):
    u = answer["controls"]
    angle = np.asarray(u["steer"][:80]) * planner.WHEEL_PER_APPLIED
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
    returns, reasons = [], []
    for k in (0, 1):
        folder = source / group / role / f"{row['name']}-{case['index']}-{k}"
        with (folder / "post.jsonl").open() as f:
            samples = list(map(json.loads, f))
        if not samples:
            cf.require_complete(folder)
            print(f"8초 이후 표본 없음 {folder}", flush=True)
            return None
        result = Outcome(row, folder, samples, branch=(role, case["t"]), origin=origin)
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
    parser.add_argument("task", choices=["plan", "returns", "audit"])
    parser.add_argument("--role", choices=["train", "dev"], default="train")
    parser.add_argument("--seconds", type=int, default=240)
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    if args.task == "plan":
        plan(Path(read(ROOT / "parent.json")["checkpoint"]), args.seconds)
    elif args.task == "returns":
        with ProcessPoolExecutor(args.jobs) as pool:
            list(pool.map(pack_return, ((args.role, row, folder) for row, folder in sources(args.role))))
    else:
        result = audit(args.role)
        save(CACHE_ROOT / f"{args.role}-audit.json", result)
        print(result)
        if not result["passed"]:
            raise SystemExit(1)
