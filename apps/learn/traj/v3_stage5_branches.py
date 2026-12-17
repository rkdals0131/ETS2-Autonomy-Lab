"""원주행을 한 번 진행하면서 각 분기점에서 8초 후보와 이후 30초 정책 주행을 병렬로 실행한다."""

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack, closing
import json
from pathlib import Path
import sys

import numpy as np
import torch

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from traj import scene as scenes, road_teacher, v3_stage5_data as data, v3_teacher as teacher
from traj.v3_stage5_data import PAIR_ROOT as ROOT, cf, loop
from city_vec import CityVec
from traj.v3_driver import V3Driver, lane_signals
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


def candidates(decoder, scene, answer, rng):
    w = teacher.observe(decoder, scene)
    change = exit_change(w)
    slow = scene["ego"]["v"] < 1.5
    start = slow and not data.closed_road(scene) and not (scene.get("stop") or {}).get("reason") and w.line > 12
    if slow and not start:
        return
    crossing = junction_or_merge(scene)
    if not (start or change.any() or crossing):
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
            return "lane", pair, commands, y
    if crossing:
        a = best(ok)
        distance = np.linalg.norm(end[:, :2] - end[a, :2], axis=-1)
        b = np.argmax(np.where(ok, distance, -np.inf))
        if distance[b] > 4.0:
            return "merge", [a, b], commands, y


def extract(role, row, folder):
    """결과를 보기 전에 같은 시점의 두 후보를 선택한다."""
    dest = ROOT / "cases" / role / row["name"]
    if (dest / "cases.json").exists():
        return data.read(dest / "cases.json")
    dest.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(row["seed"])
    decoder = teacher.CoupledDecoder()
    history = deque(maxlen=21)
    prev, cases, last = None, [], {}
    start_used = False
    for i, r in enumerate(data.records(folder)):
        scene, answer = r["scene"], r["answer"]
        if scene["ego"]["v"] >= 1.5:
            start_used = False
        if i % 10 == 0:
            pair = candidates(decoder, scene, answer, rng)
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
    pool = {k: [] for k in ("start", "lane", "merge")}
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


def complete(role, parent, jobs):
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
            drive(role, parent, jobs, pending)
    data.save(ROOT / f"{role}-observed.json", observed)


def apply_recorded(pool, answer):
    """원주행 한 번을 진행할 때, 기록된 0.2초 궤적과 0.1초 제어 요청을 제출한다."""
    path = np.asarray(answer["traj"], np.float32)
    command = answer["controls"]
    if command["dt"] != .1 or path.shape != (42, 5):
        raise ValueError("직접 제어로 수집한 8초 계획이 필요합니다.")
    trajectory = np.zeros((1, 80, 4), np.float32)
    trajectory[0, 1::2] = path[2:, 1:]
    controls = np.column_stack((command["steer"][:-1], command["accel"])).astype("f")
    lever = answer.get("lever", 0)
    pool.submit_actions(trajectory, controls[None], np.array([lever], np.int32),
                        np.zeros(1, np.uint8), np.array([answer.get("intent", lever)], np.int32))


def submit_branch(pool, driver, local, controls):
    """Reprojected plan and current corridor use the same confirmation state as deployment."""
    driver.pack(pool)
    n = len(local)
    previous, intent = torch.from_numpy(driver.state[:n, 2:4]).float().unbind(1)
    corridor = torch.from_numpy(data.v3_obs.views(driver.rows[:n])["corridor"])
    zero = torch.zeros(n, dtype=torch.bool)
    lever, request = lane_signals(torch.from_numpy(local), corridor, previous, intent, zero)
    pool.submit_actions(local, controls, lever.int().numpy(), zero.byte().numpy(), request.int().numpy())


def play(pool, driver, decoder, role, case, targets):
    """원본을 정지하고 같은 시각의 후보들을 실행한다. 8초 후부터 정책에 제어를 돌려준다."""
    src = ROOT / "cases" / role / case["row"]["name"]
    idx = case["index"]
    start = scenes.finite_scene(pool.scene(0))
    if any(start.get(key) != value for key, value in data.read(src / f"{idx}.json").items()):
        raise ValueError(f"분기 시작 상태가 기록과 다릅니다. {src} {idx}")
    with np.load(src / f"{idx}.npz") as z:
        paths, commands = z["paths"], z["controls"]
    angle = decoder.states(start, commands)[-1].numpy()
    controls = np.stack((angle / planner.WHEEL_PER_APPLIED, commands[..., 1]), axis=-1).astype("f")
    xy = [road.to_world(start["pose"], p[:, :2]) for p in paths]
    yaw = paths[..., 2] + start["pose"][2]
    with ExitStack() as files:
        logs = {}
        for k, folder in targets.items():
            data.save(folder / "job.json", dict(k=k, case=case))
            logs[k+1] = files.enter_context((folder / "post.jsonl").open("x", encoding="utf8"))
            pool.snapshot_copy(0, k+1, out=folder, duration=38.)
        while slots := pool.step_until_policy(slots=logs):
            j = round((pool.rows[0].t - case["t"]) * 10)
            if j < 80:
                # 이전에 정한 후보의 남은 구간을 현재 장면의 좌표와 시각으로 옮긴다.
                local = np.empty((len(slots), 80-j, 4), "f")
                for i, slot in enumerate(slots):
                    k, pose = slot-1, pool.scene(slot)["pose"]
                    local[i, :, :2] = road.to_ego(pose, xy[k][j:])
                    local[i, :, 2] = yaw[k, j:] - pose[2]
                    local[i, :, 3] = paths[k, j:, 3]
                submit_branch(pool, driver, local, controls[np.subtract(slots, 1), j:])
            else:
                driver.pack(pool)
                driver.enqueue(len(slots))
                for slot in slots:
                    print(json.dumps(data.sample(pool.scene(slot))), file=logs[slot])
                driver.collect().submit(pool)
    for folder in targets.values():
        cf.require_complete(folder)


def drive(role, parent, jobs, cases):
    """같은 원주행의 모든 분기점을 시각순으로 방문한다. 각 후보는 새 파일에만 쓴다."""
    cf.reject_locked(parent)
    todo = {}
    for case in cases:
        row = data.checked(role, case["row"])
        for k in (0, 1):
            folder = ROOT / "branches" / role / f"{row['name']}-{case['index']}-{k}"
            if folder.exists():
                cf.require_complete(folder)
                continue
            points = todo.setdefault(row["name"], {})
            points.setdefault(case["index"], (case, {}))[1][k] = folder
    if not todo:
        return
    sources = {row["name"]: folder for row, folder in data.sources(role)}
    driver = V3Driver(parent, batch_size=2)
    decoder = teacher.CoupledDecoder()
    with CityVec(3, threads=jobs) as pool:
        for name, points in todo.items():
            row = next(iter(points.values()))[0]["row"]
            args = loop.parity_args(row["args"])
            for opt in ("--graph", "--junctions", "--route", "--signals"):
                if opt in args:
                    pos = args.index(opt)+1
                    args[pos] = str(cf.REPO / args[pos])
            last = max(points)
            # 마지막 기록 시각도 종료 전에 분기할 수 있도록 원주행의 시간 한계를 뒤로 둔다.
            args[args.index("--seconds")+1] = str(points[last][0]["t"] + 38.)
            pool.configure(0, args, hybrid=False)
            with closing(data.records(sources[name])) as records:
                for i in range(last+1):
                    if not pool.step_until_policy(slots=[0], prepare=driver.capture if driver.graph is None else None):
                        raise RuntimeError(f"분기 전에 원주행이 끝났습니다. {name} {i}")
                    if i in points:
                        play(pool, driver, decoder, role, *points[i])
                        if i == last:
                            break
                        pool.step_until_policy(slots=[0])
                    apply_recorded(pool, next(records)["answer"])
            print(name, len(points), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=["plan", "drive", "complete"])
    parser.add_argument("role", choices=["train", "dev"])
    parser.add_argument("--parent", type=Path)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--limit", type=int)
    args = parser.parse_args()
    torch.set_num_threads(1)
    if args.task == "plan":
        plan(args.role, 240 if args.role == "train" else 50, args.jobs)
    elif args.task == "drive":
        drive(args.role, args.parent, args.jobs, data.read(ROOT / f"{args.role}-branches.json")[: args.limit])
    elif args.task == "complete":
        complete(args.role, args.parent, args.jobs)
