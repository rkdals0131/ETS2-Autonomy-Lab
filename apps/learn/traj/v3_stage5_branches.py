"""원주행을 한 번 진행하면서 각 분기점에서 8초 후보와 이후 30초 정책 주행을 병렬로 실행한다."""

import argparse
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack, closing
import json
from pathlib import Path
import sys
import time

import numpy as np
import torch

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from traj import scene as scenes, road_teacher, v3_stage5_data as data, v3_teacher as teacher
from traj.v3_stage5_data import PAIR_ROOT as ROOT, cf, loop
from city_vec import CityVec
from traj.v3_driver import V3Driver
from mppi import planner, road


def junction_or_merge(scene):
    if any(j["d_m"] <= 60 and j.get("end_m", 0) >= 0 for j in scene.get("junctions", ())):
        return True
    route = scene["route"]
    if len(route) < 2:
        return False
    origin = scenes.route_project([[0.0, 0.0]], route)[0][0]
    for lane in scene.get("lanes", ()):
        if lane.get("rel") in (-1, 1) and len(lane["pts"]) >= 2:
            s, d, _ = scenes.route_project(lane["pts"], route)
            lateral = np.abs(d[(s >= origin) & (s <= origin + 60)])
            if len(lateral) > 1 and lateral[0] > 2.5 and lateral[-1] < 2.0:
                return True
    return False


def lane_pair(w, change, progress, d, ok, score):
    """분기 지점과 끝점 모두에서 같은 쪽 차로가 목적지로 이어져야 한다."""
    st = w.st
    i = np.flatnonzero(change)[0]
    j = np.searchsorted(w.pf.s, progress).clip(0, len(w.pf.s) - 1)
    j -= ((j > 0) & (progress - w.pf.s[j - 1] < w.pf.s[j] - progress)).astype(int)
    moving = ok & (progress > 5.0) & (progress <= w.end)
    own = np.flatnonzero(moving & (np.abs(d) <= st.width[j] / 2))
    if not len(own):
        return
    left, right, _ = teacher.exit_targets(w)
    for offset, on in ((st.left, left), (st.right, right)):
        if not on[i] or not np.isfinite(offset[i]):
            continue
        branch = np.flatnonzero(
            moving & on[j] & (np.abs(d - offset[j]) <= st.width[j] / 2) & (np.abs(d) > st.width[j] / 2)
        )
        if len(branch):
            a = branch[score[branch].argmax()]
            # 두 후보의 종방향 진행 차이를 줄여 차로 선택의 영향을 비교한다.
            b = own[np.abs(progress[own] - progress[a]).argmin()]
            return [a, b]


def exit_change(w):
    """Include a first step toward an exit two or more lanes away."""
    left, right, multi = teacher.exit_targets(w)
    limit = min(200., w.end, w.exit_need["distance_m"] if multi else np.inf)
    return (w.pf.s > 0) & (w.pf.s <= limit) & (~w.st.own_on | multi) & (left | right)


def candidates(decoder, scene, answer, rng, reversal=False):
    w = teacher.observe(decoder, scene)
    change = exit_change(w)
    slow = scene["ego"]["v"] < 1.5
    start = slow and not data.closed_road(scene) and not (scene.get("stop") or {}).get("reason") and w.line > 12
    if slow and not start:
        return
    crossing = junction_or_merge(scene)
    ego = scene["ego"]
    turn = (ego.get("trailer") or {}).get("l2_m", 0) > 0 and abs(ego["yaw_rate"]) >= .08
    if not (start or change.any() or crossing or reversal or turn):
        return
    commands = teacher.lattice(decoder, scene, w, answer, rng)
    y = teacher.evaluate(decoder, scene, w, commands)
    ok = data.safety_legal(y.safety)
    if ok.sum() < 2:
        return
    end = y.paths[:, -1]
    progress, d, *_ = road_teacher.project(w.pf, end[:, :2])

    def best(mask):
        return np.where(ok & mask, y.score, -np.inf).argmax() if (ok & mask).any() else None

    if start:
        a = best((progress > 6) & (end[:, 3] > 2))
        b = best((progress < 3) & (end[:, 3] < 0.5))
        if a is not None and b is not None:
            return "start", [a, b], commands, y
        return
    if change.any():
        pair = lane_pair(w, change, progress, d, ok, y.score)
        if pair:
            kind = "multi_exit" if teacher.exit_targets(w)[2] else "lane"
            return kind, pair, commands, y
    if reversal:
        a = best(commands[:, 0, 1] >= .3)
        b = best(commands[:, 0, 1] <= -.3)
        if a is not None and b is not None:
            return "oscillation", [a, b], commands, y
    if turn:
        a = best(ok)
        b = best((np.abs(d-d[a]) > .5) & (np.abs(progress-progress[a]) < 4))
        if b is not None:
            return "turn", [a, b], commands, y
    if crossing:
        a = best(ok)
        distance = np.linalg.norm(end[:, :2] - end[a, :2], axis=-1)
        b = np.argmax(np.where(ok, distance, -np.inf))
        if distance[b] > 4.0:
            return "merge", [a, b], commands, y


def extract(role, row, folder, root=ROOT):
    """결과를 보기 전에 같은 시점의 두 후보를 선택한다."""
    dest = root / "cases" / role / row["name"]
    if (dest / "cases.json").exists():
        return data.read(dest / "cases.json")
    dest.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(row["seed"])
    decoder = teacher.CoupledDecoder()
    history = deque(maxlen=21)
    prev, cases, last = None, [], {}
    start_used = False
    recent = deque(maxlen=2)
    for i, r in enumerate(data.records(folder)):
        scene, answer = r["scene"], r["answer"]
        if scene["ego"]["v"] >= 1.5:
            start_used = False
        accel = answer["controls"]["accel"][0]
        reversal = abs(accel) >= .3 and any(abs(a) >= .3 and a*accel < 0 for a in recent)
        recent.append(accel)
        if i % 10 == 0 or reversal:
            pair = candidates(decoder, scene, answer, rng, reversal)
            if pair and not (pair[0] == "start" and start_used) and i - last.get(pair[0], -100) >= 50:
                kind, idx, controls, y = pair
                if kind == "start":
                    start_used = True
                last[kind] = i
                obs, _ = data.v3_obs.observe(scene, history, prev)
                np.savez_compressed(
                    dest / f"{i}.npz",
                    **obs,
                    paths=y.paths[idx].astype("f"),
                    controls=controls[idx].astype("f"),
                    safety=y.safety[idx],
                    quality=y.quality[idx],
                    edge_m=y.edge[idx],
                    first_control=np.column_stack((y.angles[idx, 0]/planner.WHEEL_PER_APPLIED, controls[idx, 0, 1])),
                    candidate_index=idx,
                )
                state = {k: scene.get(k) for k in ("t", "pose", "ego", "stop", "lights", "objects")}
                data.save(dest / f"{i}.json", state)
                cases.append(dict(source=row["name"], index=i, t=scene["t"], kind=kind))
        history.append(scene)
        prev = scene, answer["traj"]
    data.save(dest / "cases.json", cases)
    return cases


def prepare(source):
    role, row, folder = source
    torch.set_num_threads(1)
    data.stream_a(role, row, folder)
    pairs = extract(role, row, folder)
    print(row["name"], len(pairs), flush=True)
    return row, pairs


def plan(role, count, jobs):
    pool = {k: [] for k in data.BUCKETS}
    rows = {}
    # 이 표본은 부모 V3 정책이 방문한 상태에서만 추출한다.
    inputs = ((role, r, p) for r, p in data.sources(role) if r["policy"] != "mppi")
    with ProcessPoolExecutor(jobs) as pool_exec:
        for row, cases in pool_exec.map(prepare, inputs):
            rows[row["name"]] = row
            for case in cases:
                pool[case["kind"]].append(case)
    print(role, {k: len(v) for k, v in pool.items()}, flush=True)
    rng = np.random.default_rng(5)
    for entries in pool.values():
        rng.shuffle(entries)
    selected = []
    while len(selected) < count and any(pool.values()):
        for entries in pool.values():
            if entries and len(selected) < count:
                case = entries.pop()
                selected.append(dict(case, row=rows[case["source"]]))
    data.save(ROOT / f"{role}-branches.json", selected)


def complete(role, parent, jobs, width=16):
    """8초 이전에 끝난 경우는 기록만 남기고 다른 장면을 추가한다."""
    pending = data.read(ROOT / f"{role}-branches.json")
    seen = {(c["source"], c["index"]) for c in pending}
    observed = []
    reserve = []
    for row, folder in data.sources(role):
        path = ROOT / "cases" / role / row["name"] / "cases.json"
        if path.exists():
            reserve.extend(dict(c, row=row) for c in data.read(path) if (c["source"], c["index"]) not in seen)
    np.random.default_rng(5).shuffle(reserve)
    i = 0
    while pending:
        missing = []
        for c in pending:
            if data.pack_pair(role, c):
                observed.append(c)
            else:
                missing.append(c["kind"])
        pending = []
        for kind in missing:
            if reserve:
                j = next((j for j, c in enumerate(reserve) if c["kind"] == kind), -1)
                pending.append(reserve.pop(j))
        if pending:
            i += 1
            data.save(ROOT / f"{role}-extra-{i}.json", pending)
            drive(role, parent, jobs, pending, width)
    data.save(ROOT / f"{role}-observed.json", observed)


def apply_recorded(pool, answers):
    paths = np.asarray([a["traj"] for a in answers], np.float32)
    commands = [a["controls"] for a in answers]
    n = len(answers)
    if any(c["dt"] != .1 for c in commands) or paths.shape != (n, 42, 5):
        raise ValueError("직접 제어로 수집한 8초 계획이 필요합니다.")
    trajectory = np.zeros((n, 80, 4), np.float32)
    trajectory[:, 1::2] = paths[:, 2:, 1:]
    controls = np.array([[c["steer"][:-1], c["accel"]] for c in commands], "f").transpose(0, 2, 1).copy()
    lever = np.array([a.get("lever", 0) for a in answers], np.int32)
    intent = np.array([a.get("intent", l) for a, l in zip(answers, lever)], np.int32)
    pool.submit_actions(trajectory, controls, lever, np.zeros(n, np.uint8), intent)


class DistancePlan:
    """Follow the spatial steering profile while keeping acceleration on the policy clock."""

    def __init__(self, pose, path, controls, distance):
        self.path = path[:, :4].astype(float)
        self.path[:, :2] = road.to_world(pose, self.path[:, :2])
        self.path[:, 2] += pose[2]
        points = np.vstack((pose[:2], self.path[:, :2]))
        self.stations = distance + np.linalg.norm(np.diff(points, axis=0), axis=1).cumsum()
        self.controls = controls

    def remaining(self, pose, distance, step):
        start = self.stations.searchsorted(distance)
        idx = np.minimum(start + np.arange(len(self.path)-step), len(self.path)-1)
        path = self.path[idx]
        path[:, :2] = road.to_ego(pose, path[:, :2])
        path[:, 2] -= pose[2]
        controls = self.controls[step:].copy()
        controls[:, 0] = self.controls[idx, 0]
        return path.astype("f"), controls


def follow(pool, driver, active, plans, step):
    rows = [plans[s].remaining(pool.scene(s, sample=True)["pose"], pool.state(s)["distance"], step)
            for s in active]
    submit_branch(pool, driver, np.stack([p for p, _ in rows]), np.stack([u for _, u in rows]))


def submit_branch(pool, driver, local, controls):
    """Reprojected plan and current corridor use the same confirmation state as deployment."""
    driver.pack(pool)
    lever, request = driver.fixed_signals(local)
    pool.submit_actions(local, controls, lever, np.zeros(len(local), np.uint8), request)


def copy_candidates(pool, decoder, role, source, case, targets, batch, root):
    src = root / "cases" / role / case["row"]["name"]
    idx = case["index"]
    start = scenes.finite_scene(pool.scene(source))
    if any(start.get(key) != value for key, value in data.read(src / f"{idx}.json").items()):
        raise ValueError(f"분기 시작 상태가 기록과 다릅니다. {src} {idx}")
    with np.load(src / f"{idx}.npz") as z:
        paths, commands = z["paths"], z["controls"]
    angle = decoder.states(start, commands)[-1].numpy()
    controls = np.stack((angle / planner.WHEEL_PER_APPLIED, commands[..., 1]), axis=-1).astype("f")
    for (k, assertive), folder in targets.items():
        data.save(folder / "job.json", dict(k=k, case=case))
        slot = len(batch)
        pool.snapshot_copy(source, slot, out=folder, duration=38., assertive=assertive)
        plan = DistancePlan(start["pose"], paths[k], controls[k], pool.state(source)["distance"])
        batch[slot] = plan, folder


def play(pool, driver, batch, timing):
    """한 묶음의 분기는 시작 시각이 달라도 같은 상대 스텝을 실행한다."""
    plans = {slot: item[0] for slot, item in batch.items()}
    logs = {slot: [] for slot in batch}
    active = list(batch)
    step = 0
    while active:
        start = time.perf_counter()
        active = driver.request(pool, active)
        timing["step_s"] += time.perf_counter()-start
        if not active:
            break
        timing["frames"] += len(active)
        if step < 80:
            follow(pool, driver, active, plans, step)
        else:
            driver.enqueue_pool(pool)
            start = time.perf_counter()
            for slot in active:
                logs[slot].append(data.sample(pool.scene(slot, sample=True)))
            timing["sample_s"] += time.perf_counter()-start
            driver.collect().submit(pool)
        step += 1
    start = time.perf_counter()
    for slot, (_, folder) in batch.items():
        cf.require_complete(folder)
        with (folder / "post.jsonl").open("x", encoding="utf8") as f:
            f.writelines(json.dumps(row)+"\n" for row in logs[slot])
    timing["write_s"] += time.perf_counter()-start
    batch.clear()


def replay_sources(pool, width, jobs, sources, stack):
    """한 원주행은 한 번만 재생한다. 복제 직후 원본에 쓰기 전에 대기 행을 다시 정렬한다."""
    live = {}
    for slot, (name, points) in enumerate(jobs, width):
        row = next(iter(points.values()))[0]["row"]
        args = loop.parity_args(row["args"])
        for opt in ("--graph", "--junctions", "--route", "--signals"):
            if opt in args:
                pos = args.index(opt)+1
                args[pos] = str(cf.REPO / args[pos])
        args[args.index("--seconds")+1] = str(points[max(points)][0]["t"] + 38.)
        pool.configure(slot, args, hybrid=False)
        live[slot] = points, stack.enter_context(closing(data.records(sources[name])))
    i = 0
    while live:
        slots = pool.step_until_policy(slots=live)
        if len(slots) != len(live):
            raise RuntimeError(f"분기 전에 원주행이 끝났습니다. {i}")
        copied = False
        for slot in slots:
            points, records = live[slot]
            if i in points:
                yield slot, points.pop(i)
                copied = True
                if not points:
                    del live[slot]
        if live:
            if copied:
                slots = pool.step_until_policy(slots=live)
            apply_recorded(pool, [next(live[s][1])["answer"] for s in slots])
        i += 1


def compare_pair(role, case, root, origin):
    normal = data.pair_values(role, case, root, origin=origin)
    assertive = data.pair_values(role, case, root, origin=origin, group="assertive")
    if not normal or not assertive:
        return "incomplete"
    a, b = normal[0], assertive[0]
    product = (a[0]-a[1])*(b[0]-b[1])
    return "reversed" if product < 0 else "stable" if product > 0 else "tie"


def traffic_groups(role, cases, root, sources=None):
    grouped = {}
    for case in cases:
        origin = sources[case["source"]] if sources else None
        label = compare_pair(role, case, root, origin)
        grouped.setdefault(label, []).append(case)
    data.save(root / f"{role}-traffic.json", grouped)
    return grouped


def drive(role, parent, jobs, cases, width=16, *, root=ROOT, sources=None, check_assertive=False):
    """같은 원주행의 모든 분기점을 시각순으로 방문한다. 각 후보는 새 파일에만 쓴다."""
    cf.reject_locked(parent)
    todo = {}
    if check_assertive and width < 4:
        raise ValueError("두 교통 조건을 비교하려면 슬롯이 4개 이상 필요합니다.")
    for case in cases:
        row = data.checked(role, case["row"])
        for j in range(4 if check_assertive else 2):
            k, assertive = j % 2, j >= 2
            folder = root / ("assertive" if assertive else "branches") / role / f"{row['name']}-{case['index']}-{k}"
            if folder.exists():
                cf.require_complete(folder)
                continue
            points = todo.setdefault(row["name"], {})
            points.setdefault(case["index"], (case, {}))[1][k, assertive] = folder
    if not todo:
        return
    if sources is None:
        sources = {row["name"]: folder for row, folder in data.sources(role)}
    driver = V3Driver(parent, batch_size=width, commands=False)
    decoder = teacher.CoupledDecoder()
    timing, batch = Counter(), {}
    start = time.perf_counter()
    items = list(todo.items())
    parents = min(len(items), width // 2)
    with CityVec(width + parents, threads=jobs) as pool:
        for j in range(0, len(items), parents):
            with ExitStack() as stack:
                for slot, (case, targets) in replay_sources(pool, width, items[j:j+parents], sources, stack):
                    if len(batch)+len(targets) > width:
                        play(pool, driver, batch, timing)
                    t = time.perf_counter()
                    copy_candidates(pool, decoder, role, slot, case, targets, batch, root)
                    timing["prepare_s"] += time.perf_counter()-t
                    if len(batch) == width:
                        play(pool, driver, batch, timing)
        if batch:
            play(pool, driver, batch, timing)
    print("branch", dict(timing, wall_s=time.perf_counter()-start), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=["plan", "drive", "complete"])
    parser.add_argument("role", choices=["train", "dev"])
    parser.add_argument("--parent", type=Path)
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--batch-size", type=int, choices=(2, 4, 8, 16, 32), default=16)
    parser.add_argument("--limit", type=int)
    parser.add_argument("--check-assertive", action="store_true")
    args = parser.parse_args()
    torch.set_num_threads(1)
    if args.task == "plan":
        plan(args.role, 240 if args.role == "train" else 50, args.jobs)
    elif args.task == "drive":
        cases = data.read(ROOT / f"{args.role}-branches.json")[: args.limit]
        drive(args.role, args.parent, args.jobs, cases, args.batch_size, check_assertive=args.check_assertive)
        if args.check_assertive:
            traffic_groups(args.role, cases, ROOT)
    elif args.task == "complete":
        if args.check_assertive:
            stable = data.read(ROOT / f"{args.role}-traffic.json").get("stable", [])
            observed = [case for case in stable if data.pack_pair(args.role, case)]
            data.save(ROOT / f"{args.role}-observed.json", observed)
        else:
            complete(args.role, args.parent, args.jobs, args.batch_size)
