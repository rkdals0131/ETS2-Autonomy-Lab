"""도시 SIL에서 규칙 스택과 직접 제어 정책을 평가한다.

plan은 teacher, v3=<체크포인트>와 과거 자료 수집용 v3-teacher를 조합한다.
run은 기존 주행 계획에도 정책의 실게임 지연과 조향·가속 요청을 적용한다.
summary는 시뮬레이터 종료 사유와 GPS 도착을 구분해 기록한다.
"""
from __future__ import annotations

import argparse
import collections
import concurrent.futures
import gzip
import json
import math
import os
import secrets
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import driving_quality as quality  # noqa: E402
import city_batch as CB  # noqa: E402
import profile_chain as PC  # noqa: E402
from catalog.development import development, new_observation  # noqa: E402
import recorded_names  # noqa: E402

ROOT = CB.ROOT
PY = ROOT / "apps/learn/.venv-cuda/Scripts/python.exe"
TEACHERS = ("teacher", "teacher_b")
WORKERS = ("v3-teacher", "v3")
DEADLOCK = ("standing", "stuck")  # timeout also ends a moving truck at the experiment horizon


def finished(r):
    """A stop at a lane end can still be hundreds of metres short of a destination."""
    return r["end"] == "arrived" or (r["route_kind"] == "turn" and r["end"] in ("left_strip", "lane_end"))


def _policies(text):
    out = []
    for part in filter(None, text.split(",")):
        name, _, model = part.partition("=")
        out.append({"name": name, "model": str(Path(model).resolve()) if model else None})
    return out


def parity_args(options):
    """기존 계획에서도 실행 파일이 같은 프리셋을 해석하게 한다."""
    # 이미 저장된 계획에서도 이전 주기와 지연을 중복해서 기록하지 않는다.
    args = iter(options)
    result = []
    for arg in args:
        if arg in ("--sample-every", "--policy-latency-ms", "--actuation-delay-ms"):
            next(args)
        elif arg not in ("--traj-yaw", "--traj-no-lever", "--ets2-parity", "--direct-control", "--no-driver-taps"):
            result.append(arg)
    return [*result, "--ets2-parity"]


def plan(args):
    base = recorded_names.plan(json.loads(Path(args.from_plan).read_text(encoding="utf-8")))["runs"] if args.from_plan else CB.plan(args)
    runs = []
    for b in base:
        # Reuse the scene, never the previous policy's hybrid or collection flags.
        b = {k: v for k, v in b.items() if k != "neural_args"}
        for p in _policies(args.policies):
            extra = shlex.split(args.policy_sim_args) if args.policy_sim_args and p["name"] not in TEACHERS else []
            sim_args = list(b["args"]) + extra
            if p["name"] in WORKERS:
                sim_args = parity_args(sim_args)
            elif p["name"] not in TEACHERS:
                raise ValueError(f"지원하지 않는 정책 {p['name']}")
            runs.append({**b, "args": sim_args, "base": b["name"], "name": f"{b['name']}__{p['name']}", "policy": p["name"],
                         "model": p["model"], "phase": 0 if p["name"] in TEACHERS else 1, "dump": args.dump,
                         **({"neural_args": args.neural_args} if args.neural_args else {})})
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps({"runs": runs}, indent=1), encoding="utf-8")
    print(f"{len(base)} base runs x {len(_policies(args.policies))} policies = {len(runs)} runs")


def policy_command(r, out, python):
    script = ROOT / "apps/sim/python/traj_policy.py"
    head = f'"{python}" -E "{script}"'
    p = r["policy"]
    dump = f' --dump "{(out / r["name"] / "policy_scenes.jsonl.gz").resolve()}"' if r.get("dump") else ""
    if p in WORKERS:
        option = " --v3-teacher" if p == "v3-teacher" else ""
        if p == "v3":
            if not r.get("model"):
                raise ValueError(f"{p} requires a checkpoint")
            option = f' --{p} "{r["model"]}"'
        log = f' --log "{(out / r["name"] / "neural.jsonl.gz").resolve()}"'
        return f'{head}{option}{log}{dump} {r.get("neural_args", "")}'
    raise SystemExit(f"unknown policy {p}")


def repo_commit(exe):
    """The commit and tracked-file changes sim_city writes into samples.meta.json, read once for the batch: an exe at
    <repository>/apps/sim/<build folder>/sim_city.exe reads its repository's (city_sim.cpp write_samples_meta).
    None for an exe elsewhere: it reads them itself."""
    exe = Path(exe)
    git = lambda *a: subprocess.run(["git", "-C", str(exe.parent), *a], capture_output=True, text=True)  # noqa: E731
    top = git("rev-parse", "--show-toplevel")
    if top.returncode or len(exe.parents) < 4 or exe.parents[2] != Path(top.stdout.strip()).resolve() / "apps":
        return None
    sha = git("rev-parse", "HEAD")
    if sha.returncode:
        return None
    dirty = git("status", "--porcelain", "--untracked-files=no")
    return ["--commit", sha.stdout.strip(), "--commit-dirty", "1" if dirty.returncode == 0 and dirty.stdout.strip() else "0"]


def gzip_episode(folder):
    """episode.jsonl -> episode.jsonl.gz; the seconds it took."""
    started = time.time()
    src = folder / "episode.jsonl"
    if src.exists():
        with src.open("rb") as fi, gzip.open(str(src) + ".gz", "wb", compresslevel=6) as fo:
            shutil.copyfileobj(fi, fo)
        src.unlink()
    return time.time() - started


class PolicyWorkers:
    """One warm policy per slot, for consecutive runs with the same policy arguments."""

    def __init__(self, cwd, out, flags):
        self.cwd, self.out, self.flags = cwd, out, flags
        self.slots = {}

    @staticmethod
    def key(run):
        return run.get("neural_args", "").strip(), bool(run.get("dump")), run["policy"], run.get("model")

    def take(self, slot, todo):
        # Prefer the loaded configuration within a block of independent policy runs.
        if slot in self.slots:
            key, _ = self.slots[slot]
            for i, run in enumerate(todo):
                if run["policy"] not in WORKERS:
                    break
                if self.key(run) == key:
                    return todo.pop(i)
        return todo.pop(0)

    def command(self, slot, run, command):
        key = self.key(run)
        # Explicit per-process streams belong to the standalone worker.
        if any(arg.partition("=")[0] in ("--sample-pipe", "--sample-log", "--log", "--dump") for arg in key[0].split()):
            self.stop(slot)
            return command
        if slot in self.slots and (self.slots[slot][0] != key or self.slots[slot][1].poll() is not None):
            self.stop(slot)
        if slot not in self.slots:
            env = CB._env()
            # 상주 워커마다 컴파일 결과를 분리하고 같은 슬롯을 다시 시작할 때만 재사용한다.
            cache = Path(env.get("ETS2_NEURAL_CACHE_ROOT", self.out / "torch_cache")).resolve() / f"slot-{slot}"
            env["TORCHINDUCTOR_CACHE_DIR"] = str(cache / "inductor")
            env["TRITON_CACHE_DIR"] = str(cache / "triton")
            with (self.out / f"neural-slot{slot}.log").open("a", encoding="utf-8") as log:
                proc = subprocess.Popen(command + " --serve", cwd=self.cwd, stdin=subprocess.PIPE,
                                        stdout=log, stderr=subprocess.STDOUT, env=env, creationflags=self.flags)
            self.slots[slot] = key, proc
        _, proc = self.slots[slot]
        folder = (self.out / run["name"]).resolve()
        folder.mkdir(parents=True, exist_ok=True)
        name = "ets2-neural-" + secrets.token_hex(16)
        proc.stdin.write((json.dumps([name, str(folder), run.get("dump", False)]) + "\n").encode())
        proc.stdin.flush()
        return f"pipe:{name} {command}"

    def died(self, slot, sim):
        if slot in self.slots and self.slots[slot][1].poll() is not None:
            # A failed import can leave sim_city waiting to connect. Other slots can finish.
            print(f"policy worker exited, see {self.out / f'neural-slot{slot}.log'}", flush=True)
            if sim.poll() is None:
                sim.kill()
                sim.wait()
            self.stop(slot)
            return True
        return False

    def stop(self, slot):
        if slot not in self.slots:
            return
        _, proc = self.slots.pop(slot)
        proc.stdin.close()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            # A failed sim may never have connected. Include the venv launcher's child.
            subprocess.run(["taskkill", "/PID", str(proc.pid), "/T", "/F"], capture_output=True)
            proc.wait(timeout=5)

    def close(self):
        for _, proc in self.slots.values():
            proc.stdin.close()
        for slot in list(self.slots):
            self.stop(slot)


class Providers:
    """One resident map_lane_provider per job slot (--follow --snapshot - --serve <pipe>): the runs of a slot use it one
    after another (sim_city --provider-pipe) instead of starting their own. Its log: <out>/provider-slot<n>.log."""

    def __init__(self, dll, game, cwd, out, flags):
        self.command = [str(Path(cwd) / "research/tools/dotnet10/dotnet.exe"), dll, "--game", game, "--follow", "--snapshot", "-", "--serve"]
        self.cwd, self.out, self.flags, self.procs = cwd, out, flags, {}
        self.env = {**CB._env(), "DOTNET_CLI_TELEMETRY_OPTOUT": "1"}

    def pipe(self, slot):
        name = f"ets2-sim-{os.getpid()}-{slot}"
        p = self.procs.get(slot)
        if p is None or p.poll() is not None:
            log = open(self.out / f"provider-slot{slot}.log", "a", encoding="utf-8")
            self.procs[slot] = subprocess.Popen(self.command + [name], cwd=self.cwd, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                                env=self.env, creationflags=self.flags)
            log.close()
        return name

    def stop(self, slot):
        proc = self.procs.pop(slot, None)
        if proc is not None and proc.poll() is None:
            proc.kill()
            proc.wait()

    def close(self):
        for slot in list(self.procs):
            self.stop(slot)


@CB.batch_output
def run(args):
    runs = CB.development_runs(args)
    if args.case:
        runs = [r for r in runs if r.get("case") in args.case]
        if not runs:
            raise ValueError("No matching case in plan")
    if getattr(args, 'summary_only', False) and args.view:
        raise ValueError('--summary-only is for headless runs')
    for item in runs:
        if item["policy"] in WORKERS:
            item["args"] = parity_args(item["args"])
        elif item["policy"] not in TEACHERS:
            raise ValueError(f"지원하지 않는 정책 {item['policy']}")
    history = CB.start_history(runs) if not args.view else None
    if args.view:
        CB.check_run_names(runs)
    if args.view and any(r["policy"] != "v3" for r in runs):
        raise ValueError("The viewer requires V3 policies")
    if args.capture_frame and args.view != "capture":
        raise ValueError("--capture-frame requires --view capture")
    if args.view == "capture" and args.resident_neural:
        raise ValueError("Video capture requires one encoder per run")
    # Keep the window and warm model across consecutive scenes. Each sim_city still starts clean.
    reuse_gui = args.view == "gui" and args.jobs == 1 and len(runs) > 1
    if args.view_model:
        if not args.view:
            raise ValueError('--view-model requires --view')
        if not development(Path(args.view_model).resolve()):
            raise ValueError('공식 평가 모델은 개발 실행에서 사용할 수 없습니다.')
        for run in runs:
            run['model'] = args.view_model
    if args.view:
        for run in runs:
            if not run.get('model') or not (ROOT/run['model']).is_file():
                raise FileNotFoundError(f"모델 파일을 찾을 수 없습니다: {run.get('model')}")
    if args.view == "capture":
        sys.path.insert(0, str(ROOT / "apps/sim"))
        from viewer.figure import ffmpeg_path
        try:
            ffmpeg_path()
        except FileNotFoundError as exc:
            raise SystemExit(str(exc)) from exc
    if args.out is None or args.view_model:
        out = new_observation(runs, Path(args.out) if args.out else None).parent
        args.out = str(out)
        print(out, flush=True)
    else:
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
    exe = str((ROOT / args.exe).resolve())
    common = ["--provider", str((ROOT / args.provider).resolve()), "--game", args.game] + (repo_commit(exe) or [])
    flags = subprocess.BELOW_NORMAL_PRIORITY_CLASS if os.name == "nt" else 0
    cwd = args.cwd or ROOT
    providers = Providers(str((ROOT / args.provider).resolve()), args.game, cwd, out, flags) if args.resident_provider else None
    failures = []
    workers = PolicyWorkers(cwd, out, flags) if args.resident_neural or reuse_gui else None
    zipper = concurrent.futures.ThreadPoolExecutor(max_workers=2)
    active = []
    try:
        for phase in (0, 1):
            todo = [r for r in runs if r["phase"] == phase and CB.episode_metrics(out / r["name"]) is None]
            print(f"phase {phase}: {len(todo)} to run, {args.jobs} at a time", flush=True)
            active, times, zipping = [], [], []
            while todo or active or zipping:
                while todo and len(active) < args.jobs:
                    slot = min(set(range(args.jobs)) - {a[-1] for a in active})
                    r = workers.take(slot, todo) if workers and not args.view else todo.pop(0)
                    d = out / r["name"]
                    if d.exists():
                        shutil.rmtree(d)
                    cmd = [exe] + r["args"] + common + ["--out", str(d)] + (["--provider-pipe", providers.pipe(slot)] if providers else [])
                    if r["policy"] not in TEACHERS:
                        command = policy_command(r, out, args.python)
                        if args.view:
                            command += f" --view {args.view} --view-speed {args.view_speed}"
                            command += "".join(f" --capture-frame {i}" for i in args.capture_frame)
                        if workers and r["policy"] in WORKERS:
                            command = workers.command(slot, r, command)
                        elif workers:
                            workers.stop(slot)
                        cmd += ["--no-samples", "--traj-policy", command]
                    started = time.time()
                    with (out / f"{r['name']}.log").open("w", encoding="utf-8") as f:
                        p = subprocess.Popen(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, env=CB._env(), creationflags=flags)
                    active.append((r, p, started, len(active) + 1, slot))
                time.sleep(0.5)
                still = []
                for r, p, started, jobs, slot in active:
                    worker_failed = workers and workers.died(slot, p)
                    if p.poll() is None:
                        still.append((r, p, started, jobs, slot))
                        continue
                    if history:
                        CB.record_run(history, args, r, started, p.returncode, worker_failed)
                    if p.returncode or worker_failed:
                        failures.append(r["name"])
                        if workers:
                            workers.stop(slot)
                    if getattr(args,'summary_only',False):
                        CB.release_details(args.summary_root, r['name'])
                    zipping.append((zipper.submit(gzip_episode, out / r["name"]), {"name": r["name"], "phase": phase, "start": round(started, 3),
                                    "end": round(time.time(), 3), "jobs_at_start": jobs, "exit": p.returncode}))
                    print(f"{time.strftime('%H:%M:%S')} {r['name']}: exit {p.returncode}", flush=True)
                active = still
                for job, t in [z for z in zipping if z[0].done()]:
                    zipping.remove((job, t))
                    t = {**t, "wall_s": round(t["end"] - t["start"], 3), "gzip_s": round(job.result(), 3)}
                    times.append({k: t[k] for k in ("name", "phase", "start", "end", "wall_s", "jobs_at_start", "gzip_s", "exit")})
                    with open(out / "run_times.jsonl", "a", encoding="utf-8", newline="\n") as tf:
                        tf.write(json.dumps(times[-1]) + "\n")
            if times:
                print(f"phase {phase}: {PC.batch_line(times)}", flush=True)
    finally:
        for _, p, *_ in active:
            if p.poll() is None:
                p.kill()
                p.wait()
        zipper.shutdown(wait=True)
        if providers:
            providers.close()
        if workers:
            workers.close()
    if failures:
        raise SystemExit(f"sim_city command failed, see individual logs in {out}: {', '.join(failures)}")


def route_alignment(xy, path, goal, timeline=None):
    """Approximate ordered GPS progress, not distance driven or an arrival test."""
    def grid(points):
        s = np.r_[0., np.hypot(*np.diff(points, axis=0).T).cumsum()]
        arc = np.arange(0., s[-1] + .5)
        return np.array([np.interp(arc, s, p) for p in points.T]).T

    ref = grid(path)
    start = int(np.argmin(np.hypot(*(ref - xy[0]).T)))
    dest = int(np.argmin(np.hypot(*(ref - goal).T)))
    if dest <= start:
        return None
    # Open-end dynamic time warping. Match the driven path in order
    # against a prefix of the remaining GPS route. Both use metre spacing.
    ref = ref[start:dest+1]
    cost = np.full(len(ref), np.inf)
    cost[0] = 0.
    for x,y in grid(xy):
        d = np.hypot(ref[:, 0] - x, ref[:, 1] - y)
        # C[i,j] = d + min(up, diagonal, left). Prefix minima implement
        # left transitions without a Python loop over GPS samples.
        prev = cost.copy()
        np.minimum(cost[1:], cost[:-1], out=prev[1:])
        row = d.cumsum()
        prev[1:] -= row[:-1]
        cost = row + np.minimum.accumulate(prev)
        if timeline is not None:
            timeline.append(int(cost.argmin()))
    progress = int(cost.argmin())
    return dict(progress_m=progress, remaining_m=dest - start - progress,
                end_offset_m=round(float(np.linalg.norm(xy[-1] - ref[progress])), 1))


def gps_finish(trace, goal, route, rig=None):
    """진행률은 구동축의 경로 순서로, 목적지 거리는 차량 구성에 따른 앞범퍼로 계산한다."""
    x, y = trace[-1, -2:]
    heading = trace[-1, 1]
    front_m = (rig or {}).get("front_m", 5.2)  # 치수를 기록하지 않은 종전 주행은 기존 방식으로 평가
    front = (x + front_m * math.cos(heading), y + front_m * math.sin(heading))
    distance = math.dist(front, goal)
    percent = 100. * route["progress_m"] / (route["progress_m"] + route["remaining_m"])
    route.update(progress_pct=round(percent, 3), front_goal_m=round(distance, 2))
    return percent > 99. and distance < 10.


def episode(folder):
    path = folder / "episode.jsonl.gz"
    opener = gzip.open
    if not path.exists():
        path, opener = folder / "episode.jsonl", open
    if not path.exists():
        return None
    rows = []
    with opener(path, "rt", encoding="utf-8") as f:
        for line in f:
            r = json.loads(line)
            rows.append([r["t"]] + r["ego"][2:5] + [(r.get("lat") or [np.nan])[0]] + r["ego"][:2])
    return np.asarray(rows) if rows else None


def comfort(a):
    """Longitudinal jerk, lateral acceleration and lateral jerk on rows moving over 1 m/s."""
    if a is None or len(a) < 3:
        return None
    t, yaw, v, acc = a[:, 0], np.unwrap(a[:, 1]), a[:, 2], a[:, 3]
    dt = np.maximum(np.diff(t), 1e-3)
    yaw_rate = np.diff(yaw) / dt
    vm = 0.5 * (v[1:] + v[:-1])
    lat = vm * yaw_rate
    jerk = np.diff(acc) / dt
    lat_jerk = np.diff(lat) / dt[1:]
    moving = vm > 1.0
    if not moving.any():
        return None
    m2 = moving[1:] & moving[:-1]
    q = lambda x: float(np.percentile(np.abs(x), 95)) if len(x) else 0.0  # noqa: E731
    steer = a[:, 4]
    return {"steer_tv_s": float(np.abs(np.diff(steer)).sum()/dt.sum()) if np.isfinite(steer).all() else None,
            "jerk_p95": q(jerk[moving]), "jerk_max": float(np.abs(jerk[moving]).max()),
            "lat_acc_p95": q(lat[moving]), "lat_acc_max": float(np.abs(lat[moving]).max()),
            "lat_jerk_p95": q(lat_jerk[m2]) if m2.any() else 0.0}


def replanning(folder, until=math.inf, driving=None):
    """새 계획 시각의 1초 뒤를 기준으로 두 계획의 위치 차이를 구한다.
    가속 요청의 변화량은 정책 응답의 첫 값으로 측정한다. episode.jsonl에서
    acc는 DriveCore의 ACC 출력이고 powertrain은 차량에 적용된 값이다.
    """
    path = folder / "policy_scenes.jsonl.gz"
    if not path.exists():
        return None
    jumps, commands, ms = [], [], []
    if driving is not None and "clear" in driving:
        driving["on_route"] = np.zeros(len(driving["t"]), bool)
    previous = None
    with gzip.open(path, "rt", encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            scene, answer = row["scene"], row["answer"]
            t = scene["t"]
            if t > until:
                break
            if driving is not None and "clear" in driving:
                # The packed stop line also includes the distant route destination.
                # Exclude actual stopping approaches, not every mission with a goal.
                i = np.searchsorted(driving["t"], t)
                if i < len(driving["t"]) and driving["t"][i] == t:
                    # The reference can span multiple roads and junctions.
                    lanes = (lane for lane in scene.get("lanes", []) if lane.get("rel") == 0)
                    near = min(lanes, key=lambda lane: min(x*x+y*y for x,y in lane["pts"]), default={})
                    driving["on_route"][i] = near.get("on_route", False)
                if i < len(driving["t"]) and driving["t"][i] == t and not scene.get("objects"):
                    cap = driving["cap"][i]
                    gap = (scene.get("stop") or {}).get("distance_m", -1.)
                    line = min((scene.get("goal") or {}).get("d_m", math.inf),
                               gap if gap >= 0 else math.inf,
                               min((x[0] for x in scene.get("lights", []) if x[0] >= 0 and x[1] in (1, 2, 4)),
                                   default=math.inf))
                    driving["clear"][i] = line > 2 + .4*cap + cap**2/3 + .01
            if "solve_ms" in answer:
                ms.append(answer["solve_ms"])
            accel = answer.get("controls", {}).get("accel")
            if accel:
                commands.append((t, accel[0]))
            if not answer.get("traj") or not scene.get("pose"):
                previous = None
                continue
            x, y, yaw = scene["pose"][:3]
            dt, s, d = np.asarray(answer["traj"])[:, :3].T
            xy = complex(x, y) + (s + 1j * d) * np.exp(1j * yaw)
            if previous is not None:
                tt, points = previous
                at = t + 1.
                if tt[0] <= at <= tt[-1] and dt[0] <= 1. <= dt[-1]:
                    jumps.append(abs(np.interp(at, tt, points) - np.interp(1., dt, xy)))
            previous = t + dt, xy
    out = {}
    if jumps:
        out["replan_p95_m"] = float(np.percentile(jumps, 95))
    if len(commands) > 1 and commands[-1][0] > commands[0][0]:
        t, acc = np.asarray(commands).T
        out["request_tv_s"] = float(np.abs(np.diff(acc)).sum() / (t[-1] - t[0]))
    if ms:
        out["solve_p99_ms"] = float(np.percentile(ms, 99))
        out["solve_max_ms"] = max(ms)
    return out


def lane_end_merges(folder):
    """Attribute actual starts to the planner's contemporaneous intent, not every signal."""
    path = folder / "decisions.jsonl"
    if not path.exists():
        return None
    requested = 0
    started = done = active = 0
    with path.open(encoding="utf8") as stream:
        for line in stream:
            r = json.loads(line)
            if "decision" in r:
                m = CB.REASON.search(r["decision"])
                requested = (-1 if m[1] == "left" else 1) if m and m[2] == "lane end" else 0
            if r.get("event") == "lane change start":
                active = requested if requested == r["side"] else 0
                started += bool(active)
            elif r.get("event") in ("lane change done", "lane change interrupted"):
                done += r["event"] == "lane change done" and active == r["side"]
                active = 0
    return {"started": started, "done": done}


def load(out, runs, route_root=None, timelines=None):
    rows = []
    for r in runs:
        d = Path(r["dir"]) if r.get("dir") else out / r["name"]
        m = CB.episode_metrics(d)
        if m is None:
            continue
        trace = episode(d)
        route = alignment = None
        args = r.get("args", [])
        end = m.get("end_reason")
        if route_root and "--route" in args and trace is not None and m.get("goal_xy"):
            path = Path(route_root) / args[args.index("--route") + 1]
            line = json.loads(path.read_text(encoding="utf-8")).get("polyline")
            if line:
                xy = trace[:, -2:]
                grid = []
                route = route_alignment(xy, np.asarray(line)[:, :2], m["goal_xy"], grid)
                if route:
                    distance = np.r_[0., np.hypot(*np.diff(xy, axis=0).T).cumsum()]
                    alignment = trace[:, 0], np.interp(distance, np.arange(len(grid)), grid)
        if route_root and "--route" in args and r["route_kind"] == "own" and end == "arrived":
            if route is None:
                end = "unverified_arrival"
            elif not gps_finish(trace, m["goal_xy"], route, m.get("rig")):
                end = "off_goal"
        cfg = m.get("execution")
        if cfg and r["policy"] == "v3" and "branch" not in cfg:
            cmd = (m.get("policy") or {}).get("command", "").split()
            if "--v3" in cmd:
                cfg["branch"] = "v3-hybrid" if "--v3-hybrid" in cmd else "v3-raw"
        data = quality.read(d) if r["policy"] == "v3" else {}
        if timelines is not None and alignment is not None:
            timelines[r["name"]] = d, trace, alignment, data
        policy = m.get("policy") or {}
        plans = replanning(d, driving=data)
        rows.append({"traffic": "empty" if "--no-traffic" in args and "--inject" not in args else "traffic",
                     "model": r.get("model"), "case": r.get("case"),
                     "quality": quality.measure(trace, data, m.get("sim_s", 0.), alignment) | quality.episode(m),
                     "toll": quality.toll_result(m.get("toll")),
                     "edge_events_5cm": policy.get("edge_events_5cm"), "all_zero": policy.get("all_zero"),
                     "name": r["name"], "base": r["base"], "strip": r["strip"], "route_kind": r["route_kind"], "seed": r["seed"],
                     "policy": r["policy"], "end": end, "sim_end": m.get("end_reason"), "sim_s": m.get("sim_s", 0.0), "distance_m": m.get("distance_m", 0.0),
                     "goal_xy": m.get("goal_xy"), "final_goal_distance_m": m.get("final_goal_distance_m"),
                     "collisions": m.get("collisions", 0), "reds": m.get("red_violations", 0),
                     "execution": cfg,
                     "policy_ms": (m.get("policy") or {}).get("ms"), "policy_calls": (m.get("policy") or {}).get("calls"),
                     "stopped_s": m.get("stopped_s"), "deadlock_events": (m.get("deadlocks") or {}).get("count"),
                     "emergencies": m.get("acc_emergencies"), "changes": (m.get("lateral") or {}).get("lane_changes"),
                     "lane_end_merges": lane_end_merges(d),
                     "ai_brakes": (m.get("ai_for_ego") or {}).get("over_2"),
                     "ai_brakes_over_3": (m.get("ai_for_ego") or {}).get("over_3"),
                     "ai_max_decel": (m.get("ai_for_ego") or {}).get("max_decel_mps2"),
                     "route": route, "comfort": comfort(trace), "replanning": plans})
    return rows


def aggregate(rows, teacher_by_base):
    n = len(rows)
    ends = collections.Counter(r["end"].split(":")[0] for r in rows)
    fin = [r for r in rows if finished(r)]
    both = [(r, teacher_by_base[r["base"]]) for r in fin if r["base"] in teacher_by_base and finished(teacher_by_base[r["base"]])]
    c = [r["comfort"] for r in rows if r["comfort"]]
    mean = lambda k: float(np.mean([x[k] for x in c])) if c else None  # noqa: E731
    return {"runs": n, "ends": dict(ends), "finished": len(fin), "collisions": sum(r["collisions"] for r in rows),
            "collision_runs": sum(1 for r in rows if r["collisions"]), "red_runs": sum(1 for r in rows if r["reds"]),
            "reds": sum(r["reds"] for r in rows), "deadlocks": sum(ends[k] for k in DEADLOCK),
            "distance_km": sum(r["distance_m"] for r in rows) / 1000, "sim_h": sum(r["sim_s"] for r in rows) / 3600,
            "both_finished": len(both), "time_ratio": float(np.mean([r["sim_s"] / max(1e-6, t["sim_s"]) for r, t in both])) if both else None,
            "jerk_p95": mean("jerk_p95"), "lat_acc_p95": mean("lat_acc_p95"), "lat_acc_max": mean("lat_acc_max"), "lat_jerk_p95": mean("lat_jerk_p95")}


def pairs(rows, teacher_by_base, baseline="teacher"):
    """Per policy against the teacher on the same base run: same end, |time| and |distance| differences."""
    out = {}
    for pol in sorted({r["policy"] for r in rows} - {baseline}):
        ps = [(r, teacher_by_base[r["base"]]) for r in rows if r["policy"] == pol and r["base"] in teacher_by_base]
        if not ps:
            continue
        same = sum(1 for r, t in ps if r["end"] == t["end"])
        dt = [abs(r["sim_s"] - t["sim_s"]) for r, t in ps if r["end"] == t["end"]]
        dd = [abs(r["distance_m"] - t["distance_m"]) for r, t in ps if r["end"] == t["end"]]
        out[pol] = {"pairs": len(ps), "same_end": same, "dt_median_s": float(np.median(dt)) if dt else None,
                    "dt_max_s": float(max(dt)) if dt else None, "dd_median_m": float(np.median(dd)) if dd else None,
                    "same_collisions": sum(1 for r, t in ps if bool(r["collisions"]) == bool(t["collisions"])),
                    "same_reds": sum(1 for r, t in ps if r["reds"] == t["reds"]),
                    "differ": [[r["base"], t["end"], r["end"], round(t["sim_s"], 1), round(r["sim_s"], 1)] for r, t in ps if r["end"] != t["end"]][:40]}
    return out


def common_prefix(rows, runs, timelines):
    """Match identical simulator inputs and cut each trace at its first arrival at shared GPS progress."""
    groups = collections.defaultdict(list)
    by_name = {r["name"]: r for r in runs}
    for row in rows:
        if row["name"] in timelines:
            cfg = row.get("execution") or {}
            key = (row["strip"], row["seed"], tuple(by_name[row["name"]]["args"]), cfg.get("branch"))
            groups[key].append(row)
    pairs = []
    for group in groups.values():
        for base in group:
            if (base.get("execution") or {}).get("architecture", base["policy"]) != "v3":
                continue
            for other in group:
                if (other.get("execution") or {}).get("architecture") != "v4":
                    continue
                shared = min(r["route"]["progress_m"] for r in (base, other))
                if shared <= 0:
                    continue
                for r in (base, other):
                    folder, trace, alignment, data = timelines[r["name"]]
                    i = np.searchsorted(np.maximum.accumulate(alignment[1]), shared)
                    i = min(i, len(trace)-1)
                    end = trace[i, 0]
                    part = trace[:i+1]
                    metrics = quality.measure(part, data, end, alignment)
                    pairs.append(dict(name=r["name"], case=other["case"], model=r["model"],
                                      against=other["model"], strip=r["strip"], progress_m=shared,
                                      execution=r["execution"], traffic=r["traffic"], policy=r["policy"],
                                      end=None, comfort=comfort(part), replanning=replanning(folder, end),
                                      quality=metrics))
    return pairs


def summary(args):
    out = Path(args.out)
    if getattr(args, "compare", None):
        from catalog.development import read_plan
        runs = []
        for i, source in enumerate(args.compare):
            for r in read_plan(source/"plan.json")["runs"]:
                runs.append(dict(r, dir=str(source/r["name"]), name=f"{i}-{r['name']}"))
        out.mkdir(parents=True, exist_ok=False)
        (out/"plan.json").write_text(json.dumps(dict(runs=runs), indent=2), encoding="utf8")
    else:
        runs = recorded_names.plan(json.loads(Path(args.plan or out / "plan.json").read_text(encoding="utf-8")))["runs"]
    timelines = {}
    rows = load(out, runs, args.route_root, timelines)
    scorecard = quality.aggregate(rows)
    prefixes = common_prefix(rows, runs, timelines)
    prefix_groups = {}
    for model in dict.fromkeys(r["against"] for r in prefixes):
        for key, values in quality.aggregate([r for r in prefixes if r["against"] == model]).items():
            del values["arrived"]
            prefix_groups[f"{model} vs V3 / {key}"] = values
    reported = {r["name"] for r in rows}
    missing = [r["name"] for r in runs if r["name"] not in reported]
    teacher_by_base = {r["base"]: r for r in rows if r["policy"] == args.baseline}
    pols = [p for p in dict.fromkeys(r["policy"] for r in runs)]
    agg = {p: aggregate([r for r in rows if r["policy"] == p], teacher_by_base) for p in pols}
    strips = sorted({r["strip"] for r in rows})
    by_strip = {s: {p: aggregate([r for r in rows if r["policy"] == p and r["strip"] == s], teacher_by_base) for p in pols} for s in strips}
    pr = pairs(rows, teacher_by_base, args.baseline)
    (out / "summary.json").write_text(json.dumps({"baseline": args.baseline, "missing": missing, "policies": agg, "strips": by_strip,
                                                "pairs": pr, "rows": rows, "quality": scorecard,
                                                "prefix": prefixes, "prefix_quality": prefix_groups}, indent=1), encoding="utf-8")
    f = lambda x, n=2: "-" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{n}f}"  # noqa: E731
    lines = [f"| policy | runs | finished | collisions (runs) | red crossings (runs) | deadlock | other ends | km | time / {args.baseline} | jerk p95 | lat acc p95 / max | lat jerk p95 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    if missing:
        lines[:0] = [f"**Incomplete results.** Excluded runs without metrics: {len(missing)}.",
                     *[f"- {name}" for name in missing], ""]
    if args.route_root:
        lines[:0] = ["On GPS routes, arrival requires the simulator stop, >99% ordered progress "
                     "and the front bumper within 10 m of the goal. Raw stop reasons are in sim_end.", ""]
    for p in pols:
        a = agg[p]
        other = {k: v for k, v in a["ends"].items() if k not in ("arrived",) + DEADLOCK + ("collision",)}
        lines.append(f"| {p} | {a['runs']} | {a['finished']} | {a['collisions']} ({a['collision_runs']}) | {a['reds']} ({a['red_runs']}) | {a['deadlocks']} | "
                     f"{', '.join(f'{k} {v}' for k, v in sorted(other.items())) or '-'} | {f(a['distance_km'], 1)} | {f(a['time_ratio'])} ({a['both_finished']}) | "
                     f"{f(a['jerk_p95'])} | {f(a['lat_acc_p95'])} / {f(a['lat_acc_max'])} | {f(a['lat_jerk_p95'])} |")
    lines += ["", "Changes and lane-end merges count completions / starts. Control values are means of run summaries. "
               "Latency reports the worst run and includes the first call.",
              "", "| policy | stopped s | changes | merges | AI braking >2 count / peak m/s² | ACC emergencies | steer TV/s | accel request TV/s | replan p95 m | solve p99 / max ms |",
              "|---|---|---|---|---|---|---|---|---|---|"]
    for p in pols:
        subset = [r for r in rows if r["policy"] == p]
        def metric(key, sub=None, op=sum, digits=0):
            values = [(r[key] or {}).get(sub) if sub else r[key] for r in subset]
            return f(op(values), digits) if values and None not in values else "-"
        def completed(key):
            return metric(key, "done") + "/" + metric(key, "started")
        lines.append(f"| {p} | {metric('stopped_s', digits=1)} | {completed('changes')} | {completed('lane_end_merges')} | "
                     f"{metric('ai_brakes')} / {metric('ai_max_decel', op=max, digits=2)} | {metric('emergencies')} | "
                     f"{metric('comfort', 'steer_tv_s', np.mean, 4)} | {metric('replanning', 'request_tv_s', np.mean, 3)} | "
                     f"{metric('replanning', 'replan_p95_m', np.mean, 3)} | {metric('replanning', 'solve_p99_ms', max, 1)} / "
                     f"{metric('replanning', 'solve_max_ms', max, 1)} |")
    if args.route_root:
        lines += ["", "| run | driven m | GPS progress m | GPS remaining m | offset at end m |",
                  "|---|---|---|---|---|"]
        for row in rows:
            route = row["route"]
            if route:
                lines.append(f"| {row['name']} | {f(row['distance_m'], 1)} | {route['progress_m']} | "
                             f"{route['remaining_m']} | {route['end_offset_m']} |")
    lines += ["", "| strip | " + " | ".join(pols) + " |", "|---|" + "---|" * len(pols)]
    for s in strips:
        cells = [f"{by_strip[s][p]['finished']}/{by_strip[s][p]['runs']} c{by_strip[s][p]['collision_runs']} r{by_strip[s][p]['red_runs']} d{by_strip[s][p]['deadlocks']}" for p in pols]
        lines.append(f"| {s} | " + " | ".join(cells) + " |")
    lines += ["", f"| policy vs {args.baseline} | pairs | same end | abs dt median / max s (same end) | abs dd median m | same collision | same reds |", "|---|---|---|---|---|---|---|"]
    for p, v in pr.items():
        lines.append(f"| {p} | {v['pairs']} | {v['same_end']} | {f(v['dt_median_s'], 1)} / {f(v['dt_max_s'], 1)} | {f(v['dd_median_m'], 1)} | {v['same_collisions']} | {v['same_reds']} |")
    lines.extend(["", "## 실행 설정", "", "| 주행 | 실행 정책 | 제어 | 정책 주기 (s) | 정책 / 명령 지연 (ms) | 차량 | 운전자 가속 입력 |", "|---|---|---|---:|---:|---|---|"])
    for row in rows:
        cfg = row.get("execution")
        if not cfg:
            lines.append(f"| {row['name']} | 기록 없음 | | | | | |")
            continue
        rig = cfg["rig"]
        vehicle = ("single" if rig["trailer"] else "solo") + ("-lowered" if rig["tag_down"] else "")
        latency = (f"시계열 {cfg['policy_service_used']}건" if "policy_service_used" in cfg
                   else cfg["policy_latency_ms"])
        lines.append(f"| {row['name']} | {cfg.get('branch', row['policy'])} | {cfg['control']} | {cfg['sample_every_s']} | "
                     f"{latency} / {cfg['actuation_delay_ms']} | {vehicle} {rig['mass_kg']} kg | "
                     f"{'켜짐' if cfg['driver_taps'] else '꺼짐'} |")
    lines[:0] = quality.table(scorecard)
    if prefixes:
        lines += ["## Common GPS prefix vs V3", *quality.table(prefix_groups)]
    (out / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("plan")
    for k, d in (("--maps", ""), ("--out", None), ("--strips", None), ("--seeds", "1"), ("--draw-seed", 1), ("--common-args", None), ("--skip", None)):
        a.add_argument(k, default=d, required=d is None and k in ("--maps", "--out"))
    a.add_argument("--policies", required=True)
    a.add_argument("--from-plan", default=None, help="the base runs of this city_batch.py plan (its options then unused)")
    a.add_argument("--dump", action="store_true", help="the policies write their scenes and answers (policy_scenes.jsonl.gz)")
    a.add_argument("--neural-args", default="", help="more traj_policy.py arguments of the policy runs (--samples, --device)")
    a.add_argument("--policy-sim-args", default="", help="정책 장면의 관측 범위 등 sim_city 추가 옵션. "
                   "예를 들어 --route-ahead 250 --lane-radius 150 --object-radius 120")
    a.add_argument("--auto-share", type=float, default=0.0)
    a.add_argument("--lanes", default="first", choices=["all", "first"])
    a.add_argument("--turns", default="all", choices=["all", "none"])
    a.add_argument("--seconds", type=float, default=600)
    a.add_argument("--extra", action="append")
    a.add_argument("--traffic-per-route", action="store_true")
    a.add_argument("--paired", action="store_true")
    r = sub.add_parser("run")
    for parser in (a, r):
        parser.add_argument("--ets2-parity", action="store_true", help="정책에 기본 적용하는 직접 제어 설정을 명시한다")
    r.add_argument("--plan", required=True)
    r.add_argument("--summary-only", action="store_true", help="save compact development results only")
    r.add_argument("--out", help="required unless --view writes a new observation")
    r.add_argument("--jobs", type=int, default=10)
    r.add_argument("--case", action="append", help="select a named case from the plan")
    r.add_argument("--view", choices=("gui", "capture"), help="observe V3 plans live; use --jobs 1 to keep one window across scenes")
    r.add_argument("--capture-frame", type=int, action="append", default=[], help="also save a PNG at this zero-based video frame")
    r.add_argument("--view-model", help="override the model only for a new viewer session")
    r.add_argument("--view-speed", type=float, default=1., help="GUI rate, 0 for unlimited")
    r.add_argument("--resident-neural", action="store_true",
                   help="reuse a warm policy worker per job slot (Windows, sim_city with pipe: support)")
    r.add_argument("--exe", default="apps/sim/build/sim_city.exe")
    r.add_argument("--provider", default=str(CB.DEFAULT_PROVIDER))
    r.add_argument("--game", default=CB.DEFAULT_GAME)
    r.add_argument("--python", default=str(PY), help="정책을 실행할 Python 환경")
    r.add_argument("--cwd", default=None, help="the simulator's working folder: the plan's relative paths (maps, dotnet) resolve there")
    r.add_argument("--resident-provider", action=argparse.BooleanOptionalAction, default=True,
                   help="one provider per job slot for all its runs (the --provider build must have --serve); the same lane files as a provider per run. "
                   "--no-resident-provider: a provider per run (a build without --serve, e.g. provider-12bd984)")
    s = sub.add_parser("summary")
    s.add_argument("--baseline", default="teacher", help="policy to compare on the same base runs")
    s.add_argument("--out", required=True)
    s.add_argument("--plan", default=None)
    s.add_argument("--compare", nargs="+", type=Path, help="development run folders to pair in a new output folder")
    s.add_argument("--route-root", help="read --route files under this directory and score arrivals against GPS progress and the goal")
    args = p.parse_args(argv)
    if args.cmd == "run" and not args.out and not args.view:
        p.error("--out is required for headless runs")
    args.draw_seed = int(getattr(args, "draw_seed", 1) or 1)
    {"plan": plan, "run": run, "summary": summary}[args.cmd](args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
