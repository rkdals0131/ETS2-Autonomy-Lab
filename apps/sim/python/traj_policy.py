"""녹화 재생과 도시 SIL의 신경망 실행기.

--v3 <체크포인트>로 V4 또는 이전 V3 가중치를 불러온다.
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


class Policy:
    """The chosen planner: its trajectory every 0.2 s to 8 s and the
    lever of the chosen branch. At exit the solve times (median, p95, p99, max ms), the CUDA memory peak
    (allocated and reserved MiB) and the chosen branch counts go to the timing line."""

    def __init__(self, *, v3, device="cuda", seed=0, log=None, sample_pipe=None, sample_log=None,
                 v3_hybrid=False, v3_audit=False, v3_value_weight=None):
        t0 = time.perf_counter()
        import torch
        torch.set_num_threads(1)
        self.torch = torch
        if device != "cuda" or not torch.cuda.is_available():
            raise RuntimeError("V3Driver requires CUDA")
        from traj.v3_driver import V3Driver
        self.planner = V3Driver(v3, v3_hybrid, v3_audit, value_weight=v3_value_weight, commands=False)
        self.planner.reset_episode(seed)
        self.device = device
        self.ms = []
        self.open_log(log)
        TIMES["import_torch"] += time.perf_counter() - t0
        self.preview = None
        if sample_pipe or sample_log:
            from mppi.preview import Preview
            self.preview = Preview(sample_pipe, sample_log)
        self.warm_s = self.planner.warm()
        TIMES["policy_warm"] += self.warm_s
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
        self.log_name = Path(log).name if log else None
        self.log = gzip.open(log, "wt", encoding="utf-8", newline="\n", compresslevel=1) if log else None
        self.next_flush = time.perf_counter()+1.

    def __call__(self, scene):
        t0 = time.perf_counter()
        answer = self.planner.solve(scene, self.preview)
        self.ms.append((time.perf_counter() - t0) * 1000)
        last = self.planner.last
        answer = {**answer, "branch": last["branch"], "solve_ms": round(self.ms[-1], 1)}
        if self.log:
            answer.update(policy_log=self.log_name, policy_step=len(self.ms), choice=last["choice"])
        COUNTS["branch " + last["branch"]] += 1
        return answer

    def log_answer(self, scene):
        if self.log:
            row = {"t": scene.get("t"), **self.planner.last}
            row.update(self.planner.replay_record(), policy_step=len(self.ms))
            self.log.write(json.dumps(row, separators=(",", ":")) + "\n")
            now = time.perf_counter()
            if now >= self.next_flush:
                self.log.flush()
                self.next_flush = now+1.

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


def serve_episodes(args, view=None):
    """One Windows pipe per episode. Only the owning batch supplies paths, via stdin."""
    from contextlib import redirect_stderr

    policy = None
    requests = connections()
    for conn, folder, dump in requests:
        start = time.perf_counter() if policy else START
        folder = Path(folder)
        args.log = folder / "neural.jsonl.gz"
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
    p.add_argument("--v3", type=Path, required=True, help="CUDA V4 or archived V3 road model, RAW by default")
    p.add_argument("--view", choices=("gui", "capture"))
    p.add_argument("--capture-frame", type=int, action="append", default=[])
    p.add_argument("--view-speed", type=float, default=1.)
    p.add_argument("--v3-hybrid", action="store_true")
    p.add_argument("--v3-value-weight", type=float)
    p.add_argument("--v3-audit", action="store_true", help="log teacher labels after the policy decision")
    p.add_argument("--device", default="cuda")
    p.add_argument("--serve", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--sample-pipe", help=argparse.SUPPRESS)
    p.add_argument("--sample-log", help="record sampled paths to jsonl.gz at 5 Hz")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--log", default=None, help="each call's branch, branch costs, cost terms and times (jsonl.gz)")
    p.add_argument("--dump", default=None)
    p.add_argument("--dump-level", type=int, choices=range(10), default=9)
    args = p.parse_args(argv)
    if getattr(args, "view", None):
        if not args.log:
            p.error("--view requires --log")
        from contextlib import ExitStack
        sys.path.insert(0, str(ROOT / "apps/sim"))
        from viewer.city import City
        with ExitStack() as stack:
            view = City(stack, args)
            if args.serve:
                return serve_episodes(args, view)
            return run_policy(make_policy(args), args, sys.stdin, lambda line: print(line, flush=True), START, view)
    if args.serve:
        return serve_episodes(args)
    return run_policy(make_policy(args), args, sys.stdin, lambda line: print(line, flush=True), START)


def make_policy(args):
    return Policy(v3=args.v3, device=args.device, seed=args.seed, log=args.log,
                  sample_pipe=args.sample_pipe, sample_log=args.sample_log,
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
            view.show(scene, answer)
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
    print("policy summary: " + json.dumps(policy.summary(), sort_keys=True), file=sys.stderr, flush=True)
    print("policy timing: " + json.dumps({**{k: round(v, 4) for k, v in TIMES.items()}, **COUNTS}, sort_keys=True), file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
