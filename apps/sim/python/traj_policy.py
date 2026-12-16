"""Trajectory policies for sim_city --traj-policy and the ROS planner MPPI worker.

sim_city writes one scene per line (C7 v2 without "future", with "pose": the drive axle's world x, y,
yaw) and reads one line back: {"traj": [[dt, x, y, yaw, v], ...]} in the scene's ego frame or
{"world": [[t, x, y, yaw, v], ...]}.

  traj_policy.py replay --teacher <run dir>        the teacher run's own driven path in the world, from
                                                   the scene's time on (episode.jsonl or .gz)
  traj_policy.py route_cv                          the route line at the current speed
  traj_policy.py rule_stop [--ignore-lights]       the route line at the set speed, braking to stand
                                                   before the planner's stop in force (--ignore-lights:
                                                   not for traffic lights); no lead vehicles
  traj_policy.py net --model <entries/<name>/model.pt> [--score auto|on|off]   apps/learn/traj's network:
                                                   the most likely mode, or with the candidate scorer
                                                   (traj/scorer.py) the cheapest candidate; auto: the
                                                   scorer for the flow heads (flow, flow2) only
  traj_policy.py mppi [--device cuda|cpu] [--samples n] [--log <file.jsonl.gz>] [--set name=value,...]
                                                   apps/learn/mppi/planner.py's road MPPI: its trajectory, its
                                                   controls, the chosen branch ("branch": "lane/go") and its
                                                   lever ("lever": -1, 0, 1), the solve time ("solve_ms"); --set
                                                   overrides planner.Config fields; at exit one line
                                                   "mppi: {...}" with the solve times and CUDA memory peak
Every policy takes --dump <file.jsonl.gz> [--dump-level 0..9]: each scene with its answer.
At exit one line "policy timing: {...}" on stderr (sim_city's policy.log): seconds spent starting
(imports, the model), waiting for a scene, parsing it, in the policy (net: tensorize, forward, score,
rows), writing the answer and the dump; with the scorer the count of answers that are not the top mode.
"""
from __future__ import annotations

import time

START = time.perf_counter()

import argparse  # noqa: E402
import collections  # noqa: E402
import gzip  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import os  # noqa: E402
import sys  # noqa: E402
from pathlib import Path  # noqa: E402

import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "apps/learn"))
from traj.scene import finite_scene  # noqa: E402

HORIZON_S, STEP_S = 8.0, 0.5
TIMES = collections.defaultdict(float)
COUNTS = collections.Counter()


def route_line(scene):
    """The route polyline (ego frame) from the point nearest the drive axle on, with its arc length."""
    pts = np.asarray(scene.get("route") or [], dtype=np.float64).reshape(-1, 2)
    if len(pts) < 2:
        return np.array([[0.0, 0.0], [1.0, 0.0]]), np.array([0.0, 1.0])
    i = int(np.argmin(np.hypot(pts[:, 0], pts[:, 1])))
    pts = np.vstack([[0.0, 0.0], pts[i:]]) if i < len(pts) - 1 else np.vstack([[0.0, 0.0], pts[i - 1:]])
    seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
    keep = np.concatenate([[True], seg > 1e-6])
    pts = pts[keep]
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1])))])
    return pts, s


def along(pts, s, d):
    """Point and heading at arc length d (straight on past the end)."""
    d = float(d)
    if d >= s[-1]:
        h = math.atan2(pts[-1, 1] - pts[-2, 1], pts[-1, 0] - pts[-2, 0])
        e = d - s[-1]
        return pts[-1, 0] + e * math.cos(h), pts[-1, 1] + e * math.sin(h), h
    i = max(1, int(np.searchsorted(s, d, side="right")))
    u = (d - s[i - 1]) / max(1e-9, s[i] - s[i - 1])
    x = pts[i - 1, 0] + u * (pts[i, 0] - pts[i - 1, 0])
    y = pts[i - 1, 1] + u * (pts[i, 1] - pts[i - 1, 1])
    return x, y, math.atan2(pts[i, 1] - pts[i - 1, 1], pts[i, 0] - pts[i - 1, 0])


def on_route(scene, speeds):
    """{"traj": rows} along the route line for the speed at each grid time (dt = STEP_S, 2 STEP_S, ...)."""
    pts, s = route_line(scene)
    rows, d, v_prev = [], 0.0, float((scene.get("ego") or {}).get("v", 0.0))
    for k, v in enumerate(speeds, start=1):
        d += 0.5 * (v_prev + v) * STEP_S
        v_prev = v
        x, y, h = along(pts, s, d)
        rows.append([round(k * STEP_S, 3), round(x, 3), round(y, 3), round(h, 4), round(float(v), 3)])
    return {"traj": rows}


class RouteCV:
    def __call__(self, scene):
        v = float((scene.get("ego") or {}).get("v", 0.0))
        return on_route(scene, [v] * int(round(HORIZON_S / STEP_S)))


class RuleStop:
    """Speed planning by hand: up to the set speed at ACCEL, LAT_ACCEL in the route line's curves, a stop
    DECEL short of the planner's stop line."""
    ACCEL, DECEL, MARGIN_M, LAT_ACCEL = 0.8, 1.5, 2.0, 1.2

    def __init__(self, ignore_lights=False):
        self.ignore_lights = ignore_lights

    def __call__(self, scene):
        ego = scene.get("ego") or {}
        v = float(ego.get("v", 0.0))
        v_set = float(ego.get("set_speed", 13.9))
        stop = scene.get("stop") or {}
        reason, dist = int(stop.get("reason", 0)), float(stop.get("distance_m", -1.0))
        line = math.inf
        if reason and dist >= 0 and not (self.ignore_lights and reason == 1):
            line = dist - self.MARGIN_M
        # Curves: LAT_ACCEL at each route point's curvature (heading change over 10 m), reached at DECEL.
        pts = np.asarray(scene.get("route") or [], dtype=np.float64).reshape(-1, 2)
        curves = []
        if len(pts) >= 3:
            s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1])))])
            s -= s[int(np.argmin(np.hypot(pts[:, 0], pts[:, 1])))]
            h = np.unwrap(np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0])))
            mid = 0.5 * (s[1:] + s[:-1])
        else:
            h = []
        for k in range(len(h)):
            j = np.searchsorted(mid, [mid[k] - 5, mid[k] + 5])
            j0, j1 = max(0, j[0]), min(len(h) - 1, j[1])
            if mid[j1] - mid[j0] > 1:
                kappa = abs(h[j1] - h[j0]) / (mid[j1] - mid[j0])
                if kappa > 1e-3:
                    curves.append((mid[k], math.sqrt(self.LAT_ACCEL / kappa)))
        speeds, travelled = [], 0.0
        for _ in range(int(round(HORIZON_S / STEP_S))):
            room = line - travelled
            cap = math.sqrt(2 * self.DECEL * max(0.0, room)) if math.isfinite(room) else math.inf
            for d, vc in curves:
                if d >= travelled:
                    cap = min(cap, math.sqrt(vc * vc + 2 * self.DECEL * (d - travelled)))
            nv = min(v + self.ACCEL * STEP_S, v_set, cap)
            if room <= 0.3:
                nv = 0.0
            travelled += 0.5 * (v + nv) * STEP_S
            v = nv
            speeds.append(v)
        return on_route(scene, speeds)


class Replay:
    """The teacher's driven path (episode.jsonl, 0.2 s) in the world from the scene's time on."""

    def __init__(self, teacher):
        d = Path(teacher)
        path = d / "episode.jsonl"
        opener = open
        if not path.exists():
            path, opener = d / "episode.jsonl.gz", gzip.open
        self.rows = []
        with opener(path, "rt", encoding="utf-8") as f:
            for line in f:
                r = json.loads(line)
                x, y, yaw, v = r["ego"][:4]
                self.rows.append([r["t"], x, y, yaw, v])
        self.t = np.array([r[0] for r in self.rows])

    def __call__(self, scene):
        t = float(scene["t"])
        i = int(np.searchsorted(self.t, t - 1e-6))
        j = int(np.searchsorted(self.t, t + HORIZON_S + 1e-6))
        return {"world": self.rows[i:j]}


class Net:
    def __init__(self, model, score="auto"):
        t0 = time.perf_counter()
        sys.path.insert(0, str(ROOT / "apps/learn"))
        import torch
        from traj import scene as S
        from traj import scorer as SC
        from traj import train as T
        torch.set_num_threads(1)
        self.torch, self.S, self.SC = torch, S, SC
        t1 = time.perf_counter()
        self.net, data = T.load_model(model)
        self.grid = S.Grid(**data["grid"])
        self.score = self.net.k > 1 and (score == "on" or (score == "auto" and self.net.arch["head"] in T.N.FLOW_HEADS))
        TIMES["import_torch"] += t1 - t0
        TIMES["load_model"] += time.perf_counter() - t1

    def arrays(self, scene):
        """The scene's arrays (traj/scene.py tensorize) on the grid the model was trained on: the
        same code and object columns as the training cache."""
        return self.S.tensorize(scene, self.grid)

    def __call__(self, scene):
        S, torch = self.S, self.torch
        t0 = time.perf_counter()
        arrays = self.arrays(scene)
        inputs = [torch.from_numpy(np.array(arrays[k], dtype=np.float32)[None]) for k in S.INPUT_NAMES]
        t1 = time.perf_counter()
        with torch.no_grad():
            traj, logits = self.net(*inputs)
        t2 = time.perf_counter()
        TIMES["tensorize"] += t1 - t0
        TIMES["forward"] += t2 - t1
        k = int(torch.argmax(logits[0]))
        if self.score:
            choice = self.SC.pick(traj[0].numpy(), logits[0].numpy(), self.grid.times, arrays)
            COUNTS["scored_not_top"] += choice["index"] != k
            k = choice["index"]
            t_scored = time.perf_counter()
            TIMES["score"] += t_scored - t2
            t2 = t_scored
        out = traj[0, k].numpy()
        rows = [[round(float(t), 3), round(float(p[0]), 3), round(float(p[1]), 3), round(float(p[2]), 4), round(max(0.0, float(p[3])), 3)]
                for t, p in zip(self.grid.times, out)]
        TIMES["rows"] += time.perf_counter() - t2
        COUNTS["net"] += 1
        return {"traj": rows}


class Mppi:
    """apps/learn/mppi/planner.py's road MPPI: its weighted mean trajectory every 0.2 s to 8 s and the
    lever of the chosen branch. At exit the solve times (median, p95, p99, max ms), the CUDA memory peak
    (allocated and reserved MiB) and the chosen branch counts go to the timing line."""

    def __init__(self, device="cuda", samples=2048, seed=0, log=None, overrides=None, sample_pipe=None, sample_log=None,
                 learned=None, refined=None, rescored=None, v2=None, empty_road_filter=False, carry_plan=False,
                 transition_cost=False, v3_teacher=False, collect_rig=None, v3=None, v3_hybrid=False, v3_audit=False,
                 v3_value_weight=None):
        t0 = time.perf_counter()
        sys.path.insert(0, str(ROOT / "apps/learn"))
        import torch
        from mppi import planner as P
        torch.set_num_threads(1)
        self.torch = torch
        if device == "cuda" and not torch.cuda.is_available():
            device = "cpu"
        cfg = P.Config(samples=samples)
        for key, value in (overrides or {}).items():
            setattr(cfg, key, type(getattr(cfg, key))(value))
        learned = learned or rescored
        if v3:
            if device != "cuda":
                raise RuntimeError("V3Driver requires CUDA")
            from traj.v3_driver import V3Driver
            expert = P.RoadMppi(cfg, device=device, seed=seed) if collect_rig else None
            driver = V3Driver(v3, v3_hybrid, v3_audit, expert, value_weight=v3_value_weight)
            driver.reset_episode(seed)
            learned = v3
        elif v2:
            from traj.v2 import Driver
            driver = Driver(v2, empty_road_filter=empty_road_filter, carry_plan=carry_plan, explicit_cost=transition_cost)
            learned = v2
        elif learned or refined:
            from traj.integrated import Driver
            driver = Driver(learned or refined, rescore=bool(rescored), device=device)
        self.planner = driver if learned else P.RoadMppi(cfg, device=device, seed=seed)
        self.collect_rig = collect_rig
        if v3_teacher:
            from traj.v3_teacher import Teacher
            self.planner = Teacher(self.planner, seed)
        if collect_rig:
            self.start_writer(log)
        if learned and not rescored and not v3:
            device = "cpu"
        self.device = device
        self.ms = []
        self.open_log(log)
        TIMES["import_torch"] += time.perf_counter() - t0
        self.preview = None
        if sample_pipe or sample_log:
            from mppi.preview import Preview
            self.preview = Preview(sample_pipe, sample_log)
        self.warm_s = self.planner.warm()
        if refined:
            self.planner.providers.append(driver)
        TIMES["mppi_warm"] += self.warm_s
        if __name__ == "__main__" and device == "cuda":
            # Only in this dedicated worker. Scanning the long-lived Torch/compiler
            # graph paused a drive for ~160 ms. New scene objects still get collected.
            import atexit
            import gc
            gc.collect()
            gc.freeze()
            atexit.register(gc.unfreeze)
        if event := os.environ.get("ETS2_REPLAY_WARM_EVENT"):
            import _winapi
            handle = _winapi.OpenEventW(0x0002, False, event)  # EVENT_MODIFY_STATE
            try:
                _winapi.SetEvent(handle)
            finally:
                _winapi.CloseHandle(handle)

    def open_log(self, log):
        self.log = gzip.open(log, "wt", encoding="utf-8", newline="\n", compresslevel=1) if log else None
        self.next_flush = time.perf_counter()+1.

    def start_writer(self, log):
        from traj.v3_collect import Writer
        self.writer = Writer(Path(log).parent, self.collect_rig)
        self.planner.record = self.writer.record

    def __call__(self, scene):
        t0 = time.perf_counter()
        if self.collect_rig:
            scene = self.writer.articulate(scene)
        answer = self.planner.solve(scene, self.preview)
        self.ms.append((time.perf_counter() - t0) * 1000)
        last = self.planner.last
        answer = {**answer, "branch": last["branch"], "solve_ms": round(self.ms[-1], 1)}
        COUNTS["branch " + last["branch"]] += 1
        return answer

    def log_answer(self, scene):
        if self.log:
            self.log.write(json.dumps({"t": scene.get("t"), **self.planner.last}, separators=(",", ":")) + "\n")
            now = time.perf_counter()
            if now >= self.next_flush:
                self.log.flush()
                self.next_flush = now+1.

    def summary(self):
        if self.collect_rig:
            self.writer.flush()
        if self.log:
            self.log.close()
        ms = np.asarray(self.ms[1:] or self.ms or [0.0])
        median, p95, p99 = np.percentile(ms, (50, 95, 99))
        out = {"solve_ms_median": round(float(median), 1), "solve_ms_p95": round(float(p95), 1), "solve_ms_p99": round(float(p99), 1),
               "solve_ms_max": round(float(ms.max()), 1), "first_ms": round(self.ms[0], 1) if self.ms else 0.0,
               "warm_s": round(self.warm_s, 1)}
        if self.preview:
            self.preview.close()
            out.update(preview_sent=self.preview.sent, preview_dropped=self.preview.dropped)
        if self.device == "cuda":
            out["cuda_allocated_mib"] = round(self.torch.cuda.max_memory_allocated() / 2 ** 20, 1)
            out["cuda_reserved_mib"] = round(self.torch.cuda.max_memory_reserved() / 2 ** 20, 1)
        return out

    def reset_episode(self, args):
        self.planner.reset_episode(args.seed)
        if self.collect_rig:
            self.start_writer(args.log)
        if self.device == "cuda":
            self.torch.cuda.reset_peak_memory_stats()
        self.ms.clear()
        self.warm_s = 0.
        self.open_log(args.log)


def connections():
    from multiprocessing.connection import Listener
    for request in sys.stdin:
        pipe, folder, dump = json.loads(request)
        with Listener(rf"\\.\pipe\{pipe}", family="AF_PIPE") as listener:
            conn = listener.accept()
        yield conn, folder, dump


def preconnect(requests):
    """Let the next simulator load its map while this policy serves the current drive."""
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(next, requests, None)
        while current := pending.result():
            pending = pool.submit(next, requests, None)
            yield current


def serve_mppi(args, view=None):
    """One Windows pipe per episode. Only the owning batch supplies paths, via stdin."""
    from contextlib import redirect_stderr

    policy = None
    requests = connections()
    if view and args.view_channel:
        requests = preconnect(requests)
    for conn, folder, dump in requests:
        start = time.perf_counter() if policy else START
        folder = Path(folder)
        args.log = folder / "mppi.jsonl.gz"
        args.dump = folder / "policy_scenes.jsonl.gz" if dump else None
        TIMES.clear()
        COUNTS.clear()
        with conn:
            with (folder / "policy.log").open("w", encoding="utf-8") as log, redirect_stderr(log):
                if policy is None:
                    policy = make_policy(args)
                else:
                    policy.reset_episode(args)
                # LineProcess writes each scene in one message. An empty line ends the episode.
                scenes = iter(lambda: conn.recv_bytes().decode("utf-8"), "\n")
                if view:
                    view.reset(folder)
                run_policy(policy, args, scenes, lambda line: conn.send_bytes((line + "\n").encode()), start, view)
            conn.send_bytes(b"done\n")
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("replay")
    r.add_argument("--teacher", required=True)
    sub.add_parser("route_cv")
    s = sub.add_parser("rule_stop")
    s.add_argument("--ignore-lights", action="store_true")
    n = sub.add_parser("net")
    n.add_argument("--model", required=True)
    n.add_argument("--score", default="auto", choices=["auto", "on", "off"])
    mp = sub.add_parser("mppi")
    policy = mp.add_mutually_exclusive_group()
    policy.add_argument("--v3-teacher", action="store_true", help="offline v3 multi-lane lattice with an MPPI candidate")
    policy.add_argument("--v3", type=Path, help="CUDA v3 road model, RAW by default")
    mp.add_argument("--view", choices=("gui", "capture"))
    mp.add_argument("--capture-frame", type=int, action="append", default=[])
    mp.add_argument("--view-channel", help=argparse.SUPPRESS)
    mp.add_argument("--view-speed", type=float, default=1.)
    mp.add_argument("--v3-hybrid", action="store_true")
    mp.add_argument("--v3-value-weight", type=float)
    mp.add_argument("--v3-audit", action="store_true", help="log teacher labels after the policy decision")
    mp.add_argument("--collect-rig", choices=("solo", "single", "double", "traffic", "traffic-solo", "traffic-single", "traffic-double"), help="write offline v3 supervision next to --log")
    policy.add_argument("--learned", type=Path, help="integrated model with trajectory tracking")
    policy.add_argument("--v2", type=Path, help="candidate queries with plan-conditioned traffic response")
    mp.add_argument("--empty-road-filter", action="store_true",
                    help="compare v2 rankings with road constraints in simulations without traffic")
    mp.add_argument("--carry-plan", action="store_true",
                    help="re-evaluate the time-shifted previous v2 proposal with empty-road constraints")
    mp.add_argument("--transition-cost", action="store_true",
                    help="subtract the temporal training penalty from frozen v2 scores on empty roads")
    policy.add_argument("--rescored", type=Path, help="rank learned proposals by physical costs, no sampling")
    policy.add_argument("--refined", type=Path, help="add the selected learned trajectory to MPPI seeds")
    mp.add_argument("--device", default="cuda")
    mp.add_argument("--serve", action="store_true", help=argparse.SUPPRESS)
    mp.add_argument("--sample-pipe", help=argparse.SUPPRESS)
    mp.add_argument("--sample-log", help="record sampled paths to jsonl.gz at 5 Hz")
    mp.add_argument("--samples", type=int, default=2048)
    mp.add_argument("--seed", type=int, default=0)
    mp.add_argument("--log", default=None, help="each call's branch, branch costs, cost terms and times (jsonl.gz)")
    mp.add_argument("--set", default="", help="Config fields: name=value,name=value")
    for q in sub.choices.values():
        q.add_argument("--dump", default=None)
        q.add_argument("--dump-level", type=int, choices=range(10), default=9, help="gzip level for the scene dump")
    args = p.parse_args(argv)
    if args.cmd == "mppi" and (args.v3_hybrid or args.v3_audit) and not args.v3:
        p.error("--v3-hybrid and --v3-audit require --v3")
    if args.cmd == "mppi" and args.collect_rig and (not (args.v3_teacher or args.v3) or args.v3_hybrid
                                                  or not (args.log or args.serve)):
        p.error("--collect-rig requires --v3-teacher or RAW --v3 and --log or --serve")
    if args.cmd == "mppi" and (args.empty_road_filter or args.carry_plan or args.transition_cost) and not args.v2:
        p.error("--empty-road-filter, --carry-plan and --transition-cost require --v2")
    if getattr(args, "view", None):
        if not args.v3 or not args.log:
            p.error("--view requires --v3 and --log")
        from contextlib import ExitStack
        sys.path.insert(0, str(ROOT / "apps/sim"))
        from viewer.city import City
        with ExitStack() as stack:
            view = City(stack, args)
            if args.serve:
                return serve_mppi(args, view)
            return run_policy(make_policy(args), args, sys.stdin, lambda line: print(line, flush=True), START, view)
    if args.cmd == "mppi" and args.serve:
        return serve_mppi(args)
    return run_policy(make_policy(args), args, sys.stdin, lambda line: print(line, flush=True), START)


def make_policy(args):
    if args.cmd == "mppi":
        overrides = dict(kv.split("=", 1) for kv in filter(None, args.set.split(",")))
        return Mppi(args.device, args.samples, args.seed, args.log, overrides, args.sample_pipe, args.sample_log,
                    args.learned, args.refined, args.rescored, args.v2, args.empty_road_filter, args.carry_plan,
                    args.transition_cost, args.v3_teacher, args.collect_rig, args.v3, args.v3_hybrid, args.v3_audit,
                    args.v3_value_weight)
    if args.cmd == "replay":
        return Replay(args.teacher)
    if args.cmd == "route_cv":
        return RouteCV()
    if args.cmd == "rule_stop":
        return RuleStop(args.ignore_lights)
    return Net(args.model, args.score)


def run_policy(policy, args, scenes, send, start, view=None):
    try:
        return serve_scenes(policy, args, scenes, send, start, view)
    finally:
        # Also finish the gzip stream when a pipe closes during the final send.
        if isinstance(policy, Mppi) and policy.log and not policy.log.closed:
            policy.log.close()


def serve_scenes(policy, args, scenes, send, start, view):
    dump = gzip.open(args.dump, "wt", encoding="utf-8", compresslevel=args.dump_level) if args.dump else None
    t = time.perf_counter()
    TIMES["startup"] = t - start
    for line in scenes:
        t_in = time.perf_counter()
        TIMES["wait"] += t_in - t
        t = t_in
        if not line.strip():
            continue
        COUNTS["calls"] += 1
        try:
            scene = finite_scene(json.loads(line))
            t_parsed = time.perf_counter()
            TIMES["parse"] += t_parsed - t_in
            answer = policy(scene)
            TIMES["policy"] += time.perf_counter() - t_parsed
        except Exception as e:
            print(f"policy error: {e!r}", file=sys.stderr, flush=True)
            answer = {"traj": [], "policy_error": repr(e)}
        t_answer = time.perf_counter()
        encoded = json.dumps(answer, separators=(",", ":"))
        try:
            send(encoded)
        finally:
            # Compression and flushing can stall. Send first and still record
            # the last solved scene if the reader closed its end of the pipe.
            if isinstance(policy, Mppi) and "policy_error" not in answer:
                policy.log_answer(scene)
        if view and "policy_error" not in answer:
            if not view.show(scene, answer):
                break
        t = time.perf_counter()
        TIMES["write"] += t - t_answer
        if dump:
            dump.write('{"scene":' + line.strip() + ',"answer":' + encoded + "}\n")
            t_dumped = time.perf_counter()
            TIMES["dump"] += t_dumped - t
            t = t_dumped
    t_end = time.perf_counter()
    if dump:
        dump.close()
    TIMES["dump"] += time.perf_counter() - t_end
    if isinstance(policy, Mppi):
        print("mppi: " + json.dumps(policy.summary(), sort_keys=True), file=sys.stderr, flush=True)
    print("policy timing: " + json.dumps({**{k: round(v, 4) for k, v in TIMES.items()}, **COUNTS}, sort_keys=True), file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
