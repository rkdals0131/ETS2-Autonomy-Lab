"""실게임과 도시 SIL의 직접 제어 정책 실행기.

mppi, mppi --v3-teacher, mppi --v3 <체크포인트>를 지원한다.
정책은 장면 기준 궤적과 조향·가속 요청을 함께 반환한다.
"""
from __future__ import annotations

import time

START = time.perf_counter()

import argparse  # noqa: E402
import collections  # noqa: E402
import gzip  # noqa: E402
import json  # noqa: E402
import os  # noqa: E402
import sys  # noqa: E402
from pathlib import Path  # noqa: E402

import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "apps/learn"))
from traj.scene import finite_scene  # noqa: E402

TIMES = collections.defaultdict(float)
COUNTS = collections.Counter()


class Mppi:
    """apps/learn/mppi/planner.py's road MPPI: its weighted mean trajectory every 0.2 s to 8 s and the
    lever of the chosen branch. At exit the solve times (median, p95, p99, max ms), the CUDA memory peak
    (allocated and reserved MiB) and the chosen branch counts go to the timing line."""

    def __init__(self, device="cuda", samples=2048, seed=0, log=None, overrides=None, sample_pipe=None, sample_log=None,
                 v3_teacher=False, collect_rig=None, v3=None, v3_hybrid=False, v3_audit=False,
                 v3_value_weight=None):
        t0 = time.perf_counter()
        import torch
        from mppi import planner as P
        torch.set_num_threads(1)
        self.torch = torch
        if device == "cuda" and not torch.cuda.is_available():
            device = "cpu"
        cfg = P.Config(samples=samples)
        for key, value in (overrides or {}).items():
            setattr(cfg, key, type(getattr(cfg, key))(value))
        if v3:
            if device != "cuda":
                raise RuntimeError("V3Driver requires CUDA")
            from traj.v3_driver import V3Driver
            expert = P.RoadMppi(cfg, device=device, seed=seed) if collect_rig else None
            self.planner = V3Driver(v3, v3_hybrid, v3_audit, expert, value_weight=v3_value_weight)
            self.planner.reset_episode(seed)
        else:
            self.planner = P.RoadMppi(cfg, device=device, seed=seed)
        self.collect_rig = collect_rig
        if v3_teacher:
            from traj.v3_teacher import Teacher
            self.planner = Teacher(self.planner, seed)
        if collect_rig:
            self.start_writer(log)
        self.device = device
        self.ms = []
        self.open_log(log)
        TIMES["import_torch"] += time.perf_counter() - t0
        self.preview = None
        if sample_pipe or sample_log:
            from mppi.preview import Preview
            self.preview = Preview(sample_pipe, sample_log)
        self.warm_s = self.planner.warm()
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
    mp.add_argument("--device", default="cuda")
    mp.add_argument("--serve", action="store_true", help=argparse.SUPPRESS)
    mp.add_argument("--sample-pipe", help=argparse.SUPPRESS)
    mp.add_argument("--sample-log", help="record sampled paths to jsonl.gz at 5 Hz")
    mp.add_argument("--samples", type=int, default=2048)
    mp.add_argument("--seed", type=int, default=0)
    mp.add_argument("--log", default=None, help="each call's branch, branch costs, cost terms and times (jsonl.gz)")
    mp.add_argument("--set", default="", help="Config fields: name=value,name=value")
    mp.add_argument("--dump", default=None)
    mp.add_argument("--dump-level", type=int, choices=range(10), default=9)
    args = p.parse_args(argv)
    if (args.v3_hybrid or args.v3_audit) and not args.v3:
        p.error("--v3-hybrid and --v3-audit require --v3")
    if args.collect_rig and (not (args.v3_teacher or args.v3) or args.v3_hybrid
                                                  or not (args.log or args.serve)):
        p.error("--collect-rig requires --v3-teacher or RAW --v3 and --log or --serve")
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
    if args.serve:
        return serve_mppi(args)
    return run_policy(make_policy(args), args, sys.stdin, lambda line: print(line, flush=True), START)


def make_policy(args):
    overrides = dict(kv.split("=", 1) for kv in filter(None, args.set.split(",")))
    return Mppi(args.device, args.samples, args.seed, args.log, overrides, args.sample_pipe, args.sample_log,
                v3_teacher=args.v3_teacher, collect_rig=args.collect_rig, v3=args.v3,
                v3_hybrid=args.v3_hybrid, v3_audit=args.v3_audit, v3_value_weight=args.v3_value_weight)


def run_policy(policy, args, scenes, send, start, view=None):
    try:
        return serve_scenes(policy, args, scenes, send, start, view)
    finally:
        # Also finish the gzip stream when a pipe closes during the final send.
        if policy.log and not policy.log.closed:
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
            if "policy_error" not in answer:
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
    print("mppi: " + json.dumps(policy.summary(), sort_keys=True), file=sys.stderr, flush=True)
    print("policy timing: " + json.dumps({**{k: round(v, 4) for k, v in TIMES.items()}, **COUNTS}, sort_keys=True), file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
