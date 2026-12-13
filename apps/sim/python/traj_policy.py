"""Trajectory policies for sim_city --traj-policy (README "닫힌 고리 평가").

sim_city writes one scene per line (C7 v2 without "future", with "pose": the drive axle's world x, y,
yaw) and reads one line back: {"traj": [[dt, x, y, yaw, v], ...]} in the scene's ego frame or
{"world": [[t, x, y, yaw, v], ...]}.

  traj_policy.py replay --teacher <run dir>        the teacher run's own driven path in the world, from
                                                   the scene's time on (episode.jsonl or .gz)
  traj_policy.py pdm_closed                         ETS2 15-proposal truck planner
  traj_policy.py hydra --model <hydra.pt>          learned candidate scores
  traj_policy.py plant2                             public PlanT 2.0 (runs/plant/env Python)
  traj_policy.py route_cv                          the route line at the current speed
  traj_policy.py rule_stop [--ignore-lights]       the route line at the set speed, braking to stand
                                                   before the planner's stop in force (--ignore-lights:
                                                   not for traffic lights); no lead vehicles
  traj_policy.py net --model <entries/<name>/model.pt> [--score auto|on|off]   apps/learn/traj's network:
                                                   the most likely mode, or with the candidate scorer
                                                   (traj/scorer.py) the cheapest candidate; auto: the
                                                   scorer for the flow heads (flow, flow2) only
  traj_policy.py dagger --seed <n> (--model <model.pt> | --shift)   on-policy data (README "DAgger 자료"):
                                                   turns of the network (or of the route line moved
                                                   sideways, --shift) and of the stack ({"stack": true}),
                                                   seeded lengths --drive-s and --stack-s; --handover
                                                   offset=<m>,heading=<rad>,decel=<m/s2>,gap_s=<s>: the
                                                   stack takes over as soon as the truck is that far off
                                                   the route line, its heading that far off the line's, a
                                                   stop in force needs that deceleration, or a lead on
                                                   the route is within that time gap (each optional);
                                                   --seed-offset k: another draw of the turns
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


def research_policy(name, model):
    if name == "plant2":
        from traj.plant2 import PlanT
        return PlanT()
    if name == "pdm_closed":
        from traj.pdm_closed import plan
    else:
        from traj.hydra import load
        plan = load(model)

    def follow(scene):
        path = plan(scene)
        if not len(path):
            COUNTS["empty"] += 1
        return {"traj": [[(i+1)*STEP_S, *map(float, row)] for i, row in enumerate(path)]}

    return follow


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

    def __init__(self, device="cuda", samples=2048, seed=0, log=None, overrides=None, prior=None, explore=None,
                 sample_pipe=None, sample_log=None, prior_fit="profile", decision=None, decision_reference="accel",
                 decision_mode="direct", lane_options=None, lane_objective="shared", lane_shadow=None,
                 prepare_speed=None, prepare_choice="budget", prepare_shadow=None, lane_profiles=False):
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
        if prepare_speed:
            from mppi.guided import PrepareSpeed
            self.planner = PrepareSpeed(prepare_speed, prepare_choice, cfg=cfg, device=device, seed=seed)
        elif decision:
            from mppi.guided import Guided
            self.planner = Guided(decision, reference=decision_reference, mode=decision_mode,
                                  lateral=not lane_options, cfg=cfg, device=device, seed=seed)
        else:
            self.planner = P.RoadMppi(cfg, device=device, seed=seed)
        self.prepare_shadow = None
        if prepare_shadow:
            from traj.prepare import Policy
            self.prepare_shadow = Policy(prepare_shadow)
            self.prepare_choice = prepare_choice
        self.lane_policy = None
        self.lane_shadow = bool(lane_shadow)
        if lane_options or lane_shadow:
            from traj.options import Policy
            self.lane_policy = Policy(lane_options or lane_shadow, lane_objective)
        self.lane_profiles = lane_profiles
        if lane_profiles and not (self.lane_policy and self.lane_policy.profiles and (lane_shadow or prepare_speed)):
            raise ValueError("--lane-profiles needs a profile checkpoint and either --prepare-speed or --lane-shadow")
        self.student = None
        if prior:
            from mppi.student import StudentProvider
            self.student = StudentProvider(prior, prior_fit)
            self.planner.providers.append(self.student)
        self.device = device
        self.ms = []
        self.log = gzip.open(log, "wt", encoding="utf-8", newline="\n") if log else None
        TIMES["import_torch"] += time.perf_counter() - t0
        self.preview = None
        if sample_pipe or sample_log:
            from mppi.preview import Preview
            self.preview = Preview(sample_pipe, sample_log)
        self.warm_s = self.planner.warm()
        if self.lane_policy:
            start = time.perf_counter()
            self.lane_policy.warm()
            self.warm_s += time.perf_counter() - start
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
        if explore is not None:
            self.student.exploration = torch.Generator().manual_seed(explore)

    def __call__(self, scene):
        t0 = time.perf_counter()
        if self.lane_policy and not self.lane_shadow and not self.ms and "c2" not in scene:
            raise ValueError("--lane-options requires sim_city --lane-policy")
        answer = self.planner.solve(scene, self.preview)
        # Shadow decisions run after the ordinary solve. They only reach
        # the log, never the answer or the optimizer's next initial guess.
        if self.prepare_shadow and "obs" in scene.get("preparation", {}):
            from traj.prepare import advise
            start = time.perf_counter()
            request = scene["preparation"]
            advice = advise(request, self.prepare_shadow, self.prepare_choice, scene=scene)
            self.planner.last["preparation_shadow"] = dict(advice, choice=self.prepare_choice,
                                                            ms=round(1000*(time.perf_counter()-start), 3),
                                                            request=request)
        if self.lane_policy and "c2" in scene:
            start = time.perf_counter()
            c2 = scene["c2"]
            action, predictions, arm = self.lane_policy.propose(
                np.asarray(c2["obs"], np.float32), np.asarray(c2["mask"], bool), c2["own"], c2["keep_right"],
                c2.get("bumpers"), speed=self.lane_profiles)
            if not self.lane_shadow:
                answer["lane_action"] = action
                if arm:
                    self.planner.voluntary = (-1 if action == 1 else 1, scene["t"], scene["ego"]["v"], arm)
            output = "preferences" if self.lane_policy.classifier else "effects"
            self.planner.last["lane_option"] = {"action": action, "keep_right": c2["keep_right"],
                                                "traffic_cost": self.lane_policy.traffic_cost,
                                                output: predictions, "mask": c2["mask"][:3], "bumpers": c2.get("bumpers"),
                                                "entries": c2.get("entries"),
                                                "tree_side": scene.get("teacher", {}).get("want_side"),
                                                "ms": round((time.perf_counter() - start)*1000, 3)}
            if self.lane_profiles:
                self.planner.last["lane_option"]["arm"] = arm
            if self.lane_shadow and self.log:
                # Replay another policy at exactly these decisions without
                # running the ROS clock again. No recorded future is needed.
                self.planner.last["lane_option"].update(obs=c2["obs"], own=c2["own"])
        self.ms.append((time.perf_counter() - t0) * 1000)
        last = self.planner.last
        answer = {**answer, "branch": last["branch"], "solve_ms": round(self.ms[-1], 1)}
        if self.student and self.student.action is not None:
            answer["student_action"] = self.student.action
        COUNTS["branch " + last["branch"]] += 1
        if self.log:
            self.log.write(json.dumps({"t": scene.get("t"), **last}, separators=(",", ":")) + "\n")
        return answer

    def summary(self):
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
        if self.student:
            self.student.action, self.student.modes = None, ()
            if args.explore is not None:
                self.student.exploration.manual_seed(args.explore)
        if self.device == "cuda":
            self.torch.cuda.reset_peak_memory_stats()
        self.ms.clear()
        self.warm_s = 0.
        self.log = gzip.open(args.log, "wt", encoding="utf-8", newline="\n")


def ego_offset(scene):
    """The drive axle's signed offset from the route line (left +)."""
    p = np.asarray(scene.get("route") or [], dtype=np.float64).reshape(-1, 2)
    if len(p) < 2:
        return 0.0
    i = min(int(np.argmin(np.hypot(p[:, 0], p[:, 1]))), len(p) - 2)
    a, ab = p[i], p[i + 1] - p[i]
    n = float(np.hypot(*ab))
    return 0.0 if n < 1e-9 else float(ab[0] * -a[1] - ab[1] * -a[0]) / n


class Shift:
    """The route line at the speed now, moved sideways to a seeded target offset (DART-style
    perturbation): from the offset now to the target within RAMP_S."""
    RAMP_S = 2.0

    def __init__(self, rng, offset_m):
        self.target = float(rng.choice([-1, 1]) * rng.uniform(*offset_m))

    def __call__(self, scene):
        pts, s = route_line(scene)
        v = float((scene.get("ego") or {}).get("v", 0.0))
        start = ego_offset(scene)
        rows, d = [], 0.0
        for k in range(1, int(round(HORIZON_S / STEP_S)) + 1):
            d += v * STEP_S
            x, y, h = along(pts, s, d)
            off = start + min(1.0, k * STEP_S / self.RAMP_S) * (self.target - start)
            rows.append([round(k * STEP_S, 3), round(x - off * math.sin(h), 3), round(y + off * math.cos(h), 3), round(h, 4), round(v, 3)])
        return {"traj": rows}


def route_heading(scene):
    """The route line's heading at the point nearest the drive axle (ego frame: 0 along the truck)."""
    p = np.asarray(scene.get("route") or [], dtype=np.float64).reshape(-1, 2)
    if len(p) < 2:
        return 0.0
    i = min(int(np.argmin(np.hypot(p[:, 0], p[:, 1]))), len(p) - 2)
    return math.atan2(p[i + 1, 1] - p[i, 1], p[i + 1, 0] - p[i, 0])


STOP_MARGIN_M = RuleStop.MARGIN_M
LEAD_BODY_M = 7.5          # base_link to the truck's front (5.2) plus half a car (2.3)


def off_course(scene, limits, lead_on_route=None):
    """The first of the --handover limits the scene passes (offset, heading, decel, gap_s), or None."""
    ego = scene.get("ego") or {}
    v = float(ego.get("v", 0.0))
    if "offset" in limits and abs(ego_offset(scene)) > limits["offset"]:
        return "offset"
    if "heading" in limits and abs(route_heading(scene)) > limits["heading"]:
        return "heading"
    stop = scene.get("stop") or {}
    reason, dist = int(stop.get("reason", 0)), float(stop.get("distance_m", -1.0))
    if "decel" in limits and reason and dist >= 0 and v * v / (2 * max(0.5, dist - STOP_MARGIN_M)) > limits["decel"]:
        return "decel"
    if "gap_s" in limits and lead_on_route is not None and v > 0.5:
        gap = lead_on_route(scene.get("route") or [], scene.get("objects") or [])
        if gap - LEAD_BODY_M < 2.0 + limits["gap_s"] * v:
            return "gap"
    return None


class Dagger:
    """Turns of a driver (the network, or Shift) and of the stack, the driver first. Each turn's length
    is drawn from drive_s or stack_s (seconds, uniform, whole scenes of STEP_S); a driver's turn ends
    early when the scene passes one of the handover limits (off_course)."""

    def __init__(self, seed, model=None, shift=False, drive_s=(1.0, 6.0), stack_s=(9.0, 12.0), offset_m=(0.3, 1.5), handover=None,
                 score="auto"):
        self.rng = np.random.default_rng(seed)
        self.net = Net(model, score) if model else None
        self.shift, self.offset_m = shift, offset_m
        self.drive_s, self.stack_s = drive_s, stack_s
        self.stack, self.left, self.driver = True, 0, None
        self.handover = handover or {}
        self.lead = self.net.S.lead_on_route if self.net else None
        self.ends = collections.Counter()

    def __call__(self, scene):
        if not self.stack and self.left > 0 and self.handover:
            why = off_course(scene, self.handover, self.lead)
            if why:
                self.ends[why] += 1
                self.left = 0
            elif self.left == 1:
                self.ends["time"] += 1
        if self.left <= 0:
            self.stack = not self.stack
            span = self.stack_s if self.stack else self.drive_s
            self.left = max(1, int(round(self.rng.uniform(*span) / STEP_S)))
            if not self.stack:
                self.driver = Shift(self.rng, self.offset_m) if self.shift else self.net
        self.left -= 1
        return {"stack": True} if self.stack else self.driver(scene)


def serve_mppi(args):
    """One Windows pipe per episode. Only the owning batch supplies paths, via stdin."""
    from contextlib import redirect_stderr
    from multiprocessing.connection import Listener

    policy = None
    for request in sys.stdin:
        start = time.perf_counter() if policy else START
        pipe, folder, dump = json.loads(request)
        folder = Path(folder)
        args.log = folder / "mppi.jsonl.gz"
        args.dump = folder / "policy_scenes.jsonl.gz" if dump else None
        TIMES.clear()
        COUNTS.clear()
        with Listener(rf"\\.\pipe\{pipe}", family="AF_PIPE") as listener, listener.accept() as conn:
            with (folder / "policy.log").open("w", encoding="utf-8") as log, redirect_stderr(log):
                if policy is None:
                    policy = make_policy(args)
                else:
                    policy.reset_episode(args)
                # LineProcess writes each scene in one message. An empty line ends the episode.
                scenes = iter(lambda: conn.recv_bytes().decode("utf-8"), "\n")
                run_policy(policy, args, scenes, lambda line: conn.send_bytes((line + "\n").encode()), start)
            conn.send_bytes(b"done\n")
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("replay")
    r.add_argument("--teacher", required=True)
    sub.add_parser("route_cv")
    sub.add_parser("plant2")
    sub.add_parser("pdm_closed")
    sub.add_parser("hydra").add_argument("--model", required=True)
    s = sub.add_parser("rule_stop")
    s.add_argument("--ignore-lights", action="store_true")
    n = sub.add_parser("net")
    n.add_argument("--model", required=True)
    n.add_argument("--score", default="auto", choices=["auto", "on", "off"])
    g = sub.add_parser("dagger")
    g.add_argument("--seed", type=int, required=True)
    g.add_argument("--model", default=None)
    g.add_argument("--shift", action="store_true")
    g.add_argument("--drive-s", default="1,6")
    g.add_argument("--stack-s", default="9,12")
    g.add_argument("--offset-m", default="0.3,1.5")
    g.add_argument("--handover", default="", help="offset=<m>,heading=<rad>,decel=<m/s2>,gap_s=<s> (each optional)")
    g.add_argument("--seed-offset", type=int, default=0)
    g.add_argument("--score", default="auto", choices=["auto", "on", "off"])
    mp = sub.add_parser("mppi")
    mp.add_argument("--device", default="cuda")
    mp.add_argument("--serve", action="store_true", help=argparse.SUPPRESS)
    mp.add_argument("--sample-pipe", help=argparse.SUPPRESS)
    mp.add_argument("--sample-log", help="record sampled paths to jsonl.gz at 5 Hz")
    mp.add_argument("--explore", type=int, help="sample a prior mode each cycle with this seed")
    mp.add_argument("--prior-fit", choices=("profile", "constant"), default="profile", help="student projection (constant reproduces the first experiment)")
    mp.add_argument("--prior", help="student checkpoint")
    tactical = mp.add_mutually_exclusive_group()
    tactical.add_argument("--decision", nargs="+", help="tactical policy checkpoints to average, or current for the untrained ranker")
    tactical.add_argument("--prepare-speed", help="sim_city --prepare-speed: traj.prepare checkpoint, projected, reachable, slot, mild or firm")
    tactical.add_argument("--prepare-shadow", help="log speed advice at required lane changes without changing the plan")
    mp.add_argument("--prepare-choice", choices=("net", "selective", "budget", "effort"), default="budget")
    mp.add_argument("--decision-reference", choices=("accel", "speed"), default="accel",
                    help="track preferred acceleration or cap the speed reference over the policy horizon")
    mp.add_argument("--decision-mode", choices=("direct", "restricted", "traffic"), default="direct",
                    help="raw ranker, common admissibility with full ranker, or only learned traffic delay")
    lane = mp.add_mutually_exclusive_group()
    lane.add_argument("--lane-options", help="C2 rollout checkpoint for sim_city --lane-policy")
    lane.add_argument("--lane-shadow", help="record C2 choices only in the MPPI log, without issuing lane actions")
    mp.add_argument("--lane-profiles", action="store_true",
                    help="allow the lane model to propose speed preparation during a discretionary request")
    mp.add_argument("--lane-objective", choices=("native", "shared", "keep"), default="shared",
                    help="keep disables discretionary requests under the same lane-command interface")
    mp.add_argument("--samples", type=int, default=2048)
    mp.add_argument("--seed", type=int, default=0)
    mp.add_argument("--log", default=None, help="each call's branch, branch costs, cost terms and times (jsonl.gz)")
    mp.add_argument("--set", default="", help="Config fields: name=value,name=value")
    for q in sub.choices.values():
        q.add_argument("--dump", default=None)
        q.add_argument("--dump-level", type=int, choices=range(10), default=9, help="gzip level for the scene dump")
    args = p.parse_args(argv)
    if args.cmd == "dagger" and not (args.model or args.shift):
        raise SystemExit("dagger: --model or --shift")
    if args.cmd == "mppi" and args.explore is not None and not (args.prior and args.dump):
        p.error("--explore needs --prior and --dump")
    if args.cmd == "mppi" and args.serve:
        return serve_mppi(args)
    return run_policy(make_policy(args), args, sys.stdin, lambda line: print(line, flush=True), START)


def make_policy(args):
    pair = lambda text: tuple(float(x) for x in text.split(","))  # noqa: E731
    policy = (research_policy(args.cmd, getattr(args, "model", None)) if args.cmd in ("plant2", "pdm_closed", "hydra")
              else Mppi(args.device, args.samples, args.seed, args.log,
                   dict(kv.split("=") for kv in filter(None, args.set.split(","))), args.prior, args.explore, args.sample_pipe, args.sample_log, args.prior_fit,
                   args.decision, args.decision_reference, args.decision_mode, args.lane_options,
                   args.lane_objective, args.lane_shadow, args.prepare_speed, args.prepare_choice, args.prepare_shadow, args.lane_profiles) if args.cmd == "mppi"
              else Replay(args.teacher) if args.cmd == "replay" else RouteCV() if args.cmd == "route_cv"
              else RuleStop(args.ignore_lights) if args.cmd == "rule_stop" else Net(args.model, args.score) if args.cmd == "net"
              else Dagger(args.seed + 1000003 * args.seed_offset, args.model, args.shift, pair(args.drive_s), pair(args.stack_s),
                          pair(args.offset_m), {k: float(v) for k, v in (kv.split("=") for kv in filter(None, args.handover.split(",")))},
                          args.score))
    return policy


def run_policy(policy, args, scenes, send, start):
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
        except Exception as e:  # noqa: BLE001 - the simulator keeps the previous trajectory
            print(f"policy error: {e!r}", file=sys.stderr, flush=True)
            answer = {"traj": []}
        t_answer = time.perf_counter()
        encoded = json.dumps(answer, separators=(",", ":"))
        send(encoded)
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
    if isinstance(policy, Dagger) and policy.handover:
        print(f"handovers: {dict(policy.ends)}", file=sys.stderr, flush=True)
    if isinstance(policy, Mppi):
        print("mppi: " + json.dumps(policy.summary(), sort_keys=True), file=sys.stderr, flush=True)
    print("policy timing: " + json.dumps({**{k: round(v, 4) for k, v in TIMES.items()}, **COUNTS}, sort_keys=True), file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
