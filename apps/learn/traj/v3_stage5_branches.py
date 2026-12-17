"""같은 장면까지 명령을 재생하고 8초 후보를 따른 뒤 부모 정책으로 30초 동안 주행한다."""

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from itertools import count
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import torch

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from traj import scene as scenes, road_teacher, v3_stage5_data as data, v3_teacher as teacher
from traj.v3_stage5_data import PAIR_ROOT as ROOT, cf, loop
from traj.scene import tracking_answer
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
    for offset, on in ((st.left, st.left_on), (st.right, st.right_on)):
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


def candidates(decoder, scene, answer, rng):
    w = teacher.observe(decoder, scene)
    st, s = w.st, w.pf.s
    ahead = (s > 0) & (s <= min(200.0, w.end))
    change = ahead & ~st.own_on & (st.left_on | st.right_on)
    slow = scene["ego"]["v"] < 1.5
    start = slow and not (scene.get("stop") or {}).get("reason") and w.line > 12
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
    with (dest / "prefix.jsonl").open("w", encoding="utf8") as f:
        for i, r in enumerate(data.records(folder)):
            scene, answer = r["scene"], r["answer"]
            if scene["ego"]["v"] >= 1.5:
                start_used = False
            print(
                json.dumps({k: v for k, v in answer.items() if k != "branches"}, separators=(",", ":")),
                file=f,
            )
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
                        steer=y.angles[idx] / planner.WHEEL_PER_APPLIED,
                        safety=y.safety[idx],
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


def play(driver, role, case, k, conn, folder):
    r = data.checked(role, case["row"])
    src = ROOT / "cases" / role / r["name"]
    idx = case["index"]
    expected = data.read(src / f"{idx}.json")
    with np.load(src / f"{idx}.npz") as z:
        path = z["paths"][k]
        steer = z["steer"][k]
        accel = z["controls"][k, :, 1]
    driver.reset_episode(r["seed"])
    with (src / "prefix.jsonl").open(encoding="utf8") as prefix, (folder / "post.jsonl").open("w") as log:
        for i in count():
            line = conn.recv_bytes()
            if line == b"\n":
                conn.send_bytes(b"done\n")
                if i <= idx:
                    raise RuntimeError(f"분기 전에 종료됨 {folder}")
                return
            if i < idx:
                conn.send_bytes(next(prefix).encode())
                continue
            scene = scenes.finite_scene(json.loads(line))
            if i == idx:
                if any(scene.get(key) != value for key, value in expected.items()):
                    raise ValueError(f"분기 시작 상태가 기록과 다름 {folder}")
                xy = road.to_world(scene["pose"], path[:, :2])
                yaw = path[:, 2] + scene["pose"][2]
            if scene["t"] < case["t"] + 8.0 - 1e-6:
                # 처음 정한 후보의 남은 구간을 현재 센서 시각과 좌표로 옮긴다.
                j = round((scene["t"] - case["t"]) * 10)
                pose = scene["pose"]
                local = np.column_stack((road.to_ego(pose, xy[j:]), yaw[j:] - pose[2], path[j:, 3]))
                answer = tracking_answer(scene, local)
                answer["controls"] = dict(dt=.1, steer=np.append(steer[j:], steer[-1]).tolist(), accel=accel[j:].tolist())
                driver.plan = scene, answer["traj"]
                driver.history.append(scene)
            else:
                answer = driver.solve(scene)
                print(json.dumps(data.sample(scene)), file=log)
            conn.send_bytes((json.dumps(answer, allow_nan=False) + "\n").encode())


def worker(role, parent):
    from multiprocessing.connection import Listener

    driver = V3Driver(parent, value_weight=0.0)
    driver.capture()
    for line in sys.stdin:
        pipe, path, _ = json.loads(line)
        folder = Path(path)
        job = data.read(folder / "job.json")
        with Listener(rf"\\.\pipe\{pipe}", family="AF_PIPE") as server, server.accept() as conn:
            play(driver, role, job["case"], job["k"], conn, folder)


def drive(role, parent, jobs, cases):
    cb = loop.CB
    dest = ROOT / "branches" / role
    dest.mkdir(parents=True, exist_ok=True)
    todo = deque()
    for case in cases:
        r = data.checked(role, case["row"])
        for k in (0, 1):
            name = f"{r['name']}-{case['index']}-{k}"
            folder = dest / name
            if folder.exists():
                cf.require_complete(folder)
                continue
            todo.append((case, k, name))
    flags = subprocess.BELOW_NORMAL_PRIORITY_CLASS
    providers = loop.Providers(str(cb.DEFAULT_PROVIDER), cb.DEFAULT_GAME, cf.REPO, dest, flags)
    workers = loop.MppiWorkers(cf.REPO, dest, flags)
    cmd = subprocess.list2cmdline(
        [
            sys.executable,
            "-E",
            str(Path(__file__).resolve()),
            "worker",
            role,
            "--parent",
            str(parent.resolve()),
        ]
    )
    active = {}
    try:
        while todo or active:
            while todo and len(active) < jobs:
                slot = next(i for i in range(jobs) if i not in active)
                case, k, name = todo.popleft()
                folder = dest / name
                data.save(folder / "job.json", dict(k=k, case=case))
                policy = workers.command(slot, dict(name=name, policy="v3", model=str(parent)), cmd)
                args = loop.parity_args(case["row"]["args"])
                args[args.index("--seconds") + 1] = str(round(case["t"] + 38.0, 3))
                params = [
                    str(cf.REPO / "apps/sim/build/sim_city.exe"),
                    *args,
                    "--provider",
                    str(cb.DEFAULT_PROVIDER),
                    "--provider-pipe",
                    providers.pipe(slot),
                    "--game",
                    cb.DEFAULT_GAME,
                    "--out",
                    str(folder),
                    "--no-samples",
                    "--traj-policy",
                    policy,
                ]
                with (folder / "sim.log").open("xb") as log:
                    proc = subprocess.Popen(
                        params,
                        cwd=cf.REPO,
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        env=cb._env(),
                        creationflags=flags,
                    )
                active[slot] = proc, folder
            time.sleep(0.2)
            for slot, (proc, folder) in list(active.items()):
                if workers.died(slot, proc) or proc.poll() not in (None, 0):
                    raise RuntimeError(folder)
                if proc.poll() == 0:
                    cf.require_complete(folder)
                    del active[slot]
                    print(folder.name, len(todo), flush=True)
    finally:
        for proc, _ in active.values():
            cf.stop_sim(proc)
        workers.close()
        providers.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=["plan", "drive", "worker", "complete"])
    parser.add_argument("role", choices=["train", "dev"])
    parser.add_argument("--parent", type=Path)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--limit", type=int)
    parser.add_argument("--serve", action="store_true")
    args = parser.parse_args()
    torch.set_num_threads(1)
    if args.task == "plan":
        plan(args.role, 240 if args.role == "train" else 50, args.jobs)
    elif args.task == "drive":
        drive(args.role, args.parent, args.jobs, data.read(ROOT / f"{args.role}-branches.json")[: args.limit])
    elif args.task == "complete":
        complete(args.role, args.parent, args.jobs)
    else:
        worker(args.role, args.parent)
