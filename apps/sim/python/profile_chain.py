"""Where the time of the closed loop and DAgger chain goes (README "실행 시간 측정").

  profile_chain.py runs <batch dir> [...] [--plan <plan.json>]
      per run sim_city's phases (metrics.json: phase_ms, cost_ms, policy), the policy child's
      (policy.log's "policy timing:" line) and the process's wall time (closed_loop.py's
      run_times.jsonl, else the run log's creation and last write); summed over the runs
  profile_chain.py train <train.json>      traj train --profile's seconds per epoch and phase
  profile_chain.py cache <cache dir>       traj cache's timing.json
  profile_chain.py forward --model <model.pt> --scenes <policy_scenes.jsonl.gz> [--devices cpu,cuda]
      the policy network per call at batch 1, 10, 32 (CPU one thread as traj_policy.py; CUDA; ONNX
      Runtime CPU); the game closed for cuda
  profile_chain.py measure --exe <sim_city.exe> --out <dir> [--data-root <main tree>]
      the fixed workloads, the game closed: plan-a's first 20 runs at 10 jobs and at 1 job, the
      r2u-100k closed loop (36 runs, 10 jobs), 3 epochs of r2u training with --profile (the split
      copied to the GPU and not), a cache of the 1-job runs, the forward timing; then report.md

Old runs (before phase_ms) have no graph load, reset and samples times: those fall in "outside".
"""
from __future__ import annotations

import argparse
import gzip
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]

TOP = ("control_with_acc", "traffic", "planner", "provider", "ego_on_graph", "logs")


def mean_concurrency(intervals):
    """Per (start, end) interval: the time-averaged number of intervals running during it, itself included."""
    out = []
    for s, e in intervals:
        span = e - s
        if span <= 0:
            out.append(1.0)
            continue
        out.append(sum(max(0.0, min(e, e2) - max(s, s2)) for s2, e2 in intervals) / span)
    return out


def batch_line(times):
    """One line for closed_loop.py run's rows (run_times.jsonl): wall, mean run, mean concurrency, gzip."""
    if not times:
        return "no runs"
    spans = [(t["start"], t["end"]) for t in times]
    conc = mean_concurrency(spans)
    wall = max(e for _, e in spans) - min(s for s, _ in spans)
    walls = [t["wall_s"] for t in times]
    return (f"{len(times)} runs in {wall:.1f} s wall, run {sum(walls) / len(walls):.1f} s mean ({max(walls):.1f} max), "
            f"{sum(conc) / len(conc):.2f} running at once on average, gzip {sum(t.get('gzip_s', 0.0) for t in times):.1f} s")


def policy_timing(text):
    """The last "policy timing: {...}" line of a policy.log, or None."""
    found = None
    for line in text.splitlines():
        if line.startswith("policy timing: "):
            found = json.loads(line[len("policy timing: "):])
    return found


def run_phases(m, process_s=None):
    """[(key, depth, label, seconds or None)] of one run's metrics.json. cost_ms nests lateral (lcc_mpc,
    junction_turns) and acc_mpc in control_with_acc, phase_ms.scene (the policy calls) in logs."""
    c, ph, pol = m.get("cost_ms") or {}, m.get("phase_ms"), m.get("policy") or {}
    s = lambda k, d=c: d[k] / 1000 if d and d.get(k) is not None else None  # noqa: E731
    loop = float(m.get("wall_s", 0.0))
    lateral, lcc, junction = s("lateral") or 0.0, s("lcc_mpc") or 0.0, s("junction_turns") or 0.0
    acc, control, logs = s("acc_mpc") or 0.0, s("control_with_acc") or 0.0, s("logs") or 0.0
    policy = pol.get("ms", 0.0) / 1000
    first = s("policy_first", ph) if ph else (pol.get("max_ms", 0.0) / 1000 if pol else 0.0)
    scene = s("scene", ph) if ph else None
    graph, reset, samples = (s("graph_load", ph), s("reset", ph), s("samples", ph)) if ph else (None, None, None)
    provider_start = s("provider_start_ms", m)
    top = sum(s(k) or 0.0 for k in TOP)
    rows = []
    if process_s is not None:
        rows.append(("process", 0, "process (sim_city start to exit)", process_s))
    rows += [("graph_load", 1, "graph load", graph),
             ("reset", 1, "reset", reset),
             ("provider_start", 2, "provider start", provider_start),
             ("reset_rest", 2, "reset rest (policy spawn, traffic, tree)", None if reset is None else reset - (provider_start or 0.0)),
             ("loop", 1, "step loop (wall_s)", loop),
             ("control", 2, "control (lateral + ACC)", control),
             ("lcc_mpc", 3, "LCC MPC", lcc),
             ("junction_turns", 3, "junction turns", junction),
             ("lateral_rest", 3, "lateral rest", lateral - lcc - junction),
             ("acc_mpc", 3, "ACC MPC", acc),
             ("control_rest", 3, "control rest", control - lateral - acc),
             ("traffic", 2, "traffic", s("traffic")),
             ("planner", 2, "planner", s("planner")),
             ("provider", 2, "provider updates", s("provider")),
             ("ego_on_graph", 2, "ego on graph", s("ego_on_graph")),
             ("logs", 2, "logs", logs),
             ("scene", 3, "scenes (policy call included)", scene),
             ("policy", 4 if scene is not None else 3, "policy wait", policy),
             ("policy_first", 5 if scene is not None else 4, "first call", first),
             ("logs_rest", 3, "episode log and rest", logs - (scene if scene is not None else policy)),
             ("loop_rest", 2, "loop rest (stops, turns, AI watch)", loop - top),
             ("samples", 1, "samples written", samples)]
    if process_s is not None:
        inside = loop + sum(v for v in (graph, reset, samples) if v is not None)
        rows.append(("outside", 1, "outside the measured phases" + (" (old run: graph, reset, samples too)" if ph is None else ""),
                     process_s - inside))
    return rows


def _times(batch):
    """name -> (start, end) of each run: run_times.jsonl, else the run log's creation and last write."""
    out = {}
    f = batch / "run_times.jsonl"
    if f.exists():
        for line in f.read_text(encoding="utf-8").splitlines():
            if line.strip():
                t = json.loads(line)
                out[t["name"]] = (t["start"], t["end"])
    for log in batch.glob("*.log"):
        if log.stem not in out and (batch / log.stem / "metrics.json").exists():
            st = log.stat()
            out[log.stem] = (getattr(st, "st_birthtime", st.st_ctime), st.st_mtime)
    return out


def load_runs(batch, names=None):
    batch = Path(batch)
    times = _times(batch)
    rows = []
    for m in sorted(batch.glob("*/metrics.json")):
        name = m.parent.name
        if names is not None and name not in names:
            continue
        pol = m.parent / "policy.log"
        span = times.get(name)
        rows.append({"name": name, "metrics": json.loads(m.read_text(encoding="utf-8")),
                     "policy": policy_timing(pol.read_text(encoding="utf-8", errors="replace")) if pol.exists() else None,
                     "span": span})
    conc = mean_concurrency([r["span"] for r in rows if r["span"]])
    for r, c in zip([r for r in rows if r["span"]], conc):
        r["concurrency"] = c
    return rows


def md(header, rows):
    return "\n".join(["| " + " | ".join(header) + " |", "|" + "---|" * len(header)] + ["| " + " | ".join(str(x) for x in r) + " |" for r in rows])


def runs_report(rows, title):
    """The phase table (seconds summed over the runs, per run, share of the processes' time) and the policy child's."""
    if not rows:
        return f"## {title}\n\nno runs\n"
    sums, counts, labels, order = {}, {}, {}, []
    for r in rows:
        process = r["span"][1] - r["span"][0] if r["span"] else None
        for key, depth, label, v in run_phases(r["metrics"], process):
            if key not in labels:
                order.append(key)
                labels[key] = ("&nbsp;&nbsp;" * depth) + label
            if v is not None:
                sums[key] = sums.get(key, 0.0) + v
                counts[key] = counts.get(key, 0) + 1
    base = sums.get("process") or sums.get("loop") or 1.0
    table = [[labels[k], counts.get(k, 0), f"{sums.get(k, 0.0):.1f}", f"{sums.get(k, 0.0) / max(1, counts.get(k, 0)):.2f}",
              f"{100 * sums.get(k, 0.0) / base:.1f}"] for k in order if k in sums]
    spans = [r["span"] for r in rows if r["span"]]
    head = [f"## {title}", ""]
    if spans:
        wall = max(e for _, e in spans) - min(s for s, _ in spans)
        conc = [r["concurrency"] for r in rows if "concurrency" in r]
        sim = sum(r["metrics"].get("sim_s", 0) for r in rows)
        head.append(f"{len(rows)} runs, batch wall {wall:.1f} s ({len(rows) / max(wall, 1e-9) * 3600:.0f} runs/h), "
                    f"{sum(conc) / len(conc):.2f} running at once on average, sim {sim / 3600:.2f} h")
        if wall > 0 and len(spans) == len(rows):
            calls = sum(r["metrics"].get("policy", {}).get("calls", 0) for r in rows)
            head[-1] += f" ({sim / wall:.2f} sim s/s, {calls / wall:.2f} policy calls/s)"
    else:
        head.append(f"{len(rows)} runs (no start and end times)")
    out = head + ["", md(["phase", "runs", "total s", "per run s", "% of " + ("process" if "process" in sums else "loop")], table)]
    pols = [r["policy"] for r in rows if r["policy"]]
    if pols:
        setup = ("startup", "import_torch", "load_model", "mppi_warm")
        keys = [k for k in setup if any(k in p for p in pols)]
        keys += ["wait", "parse", "policy", "tensorize", "forward", "rows", "write", "dump"]
        calls = sum(p.get("calls", 0) for p in pols)
        nets = sum(p.get("net", 0) for p in pols)
        prow = []
        for k in keys:
            tot = sum(p.get(k, 0.0) for p in pols)
            per = nets if k in ("tensorize", "forward", "rows") else calls
            prow.append([k, f"{tot:.1f}", f"{tot / len(pols):.2f} s/run" if k in setup else f"{1000 * tot / max(1, per):.2f}"])
        out += ["", f"policy child: {len(pols)} runs, {calls} calls, {nets} network calls", "",
                md(["phase", "total s", "per call ms (net calls for tensorize/forward/rows)"], prow)]
    return "\n".join(out) + "\n"


def train_report(path):
    t = json.loads(Path(path).read_text(encoding="utf-8"))
    rows, sums = [], {}
    prev = 0.0
    for h in t.get("history", []):
        p = h.get("profile") or {}
        for k, v in p.items():
            sums[k] = sums.get(k, 0.0) + v
        rows.append([h["epoch"], f"{h['wall_s'] - prev:.1f}"] + [f"{p.get(k, 0.0):.2f}" for k in ("batch", "forward", "backward", "optimizer", "epoch_end", "validation")])
        prev = h["wall_s"]
    total = sum(sums.values()) or 1.0
    rows.append(["share %", ""] + [f"{100 * sums.get(k, 0.0) / total:.1f}" for k in ("batch", "forward", "backward", "optimizer", "epoch_end", "validation")])
    head = (f"## training {t.get('name')}: {t.get('train_samples')} samples, batch {t.get('cfg', {}).get('batch')}, device {t.get('device')}, "
            f"split on the device {t.get('data_on_device')}, peak {t.get('cuda_peak_mib', 0):.0f} MiB, {t.get('samples_per_s', 0):.0f} samples/s")
    return head + "\n\n" + md(["epoch", "wall s", "batch", "forward", "backward", "optimizer", "epoch end", "validation"], rows) + "\n"


def cache_report(folder):
    t = json.loads((Path(folder) / "timing.json").read_text(encoding="utf-8"))
    files = [f for f in t["files"] if "file_s" in f]
    sums = {k: sum(f.get(k, 0.0) for f in files) for k in ("read_s", "parse_s", "tensorize_s", "file_s")}
    n = sum(f.get("samples", 0) for f in files)
    rows = [[k, f"{v:.1f}", f"{1000 * v / max(1, n):.2f}"] for k, v in sums.items()]
    rows.append(["stack and save", f"{t['save_s']:.1f}", ""])
    slow = sorted(files, key=lambda f: -f["file_s"])[:5]
    return (f"## cache {folder}: {len(files)} files, {n} samples, {t['files_s'] + t['save_s']:.1f} s\n\n" + md(["phase", "s", "ms per sample"], rows)
            + "\n\nslowest files: " + ", ".join(f"{Path(f['path']).parent.name} {f['file_s']:.1f} s ({f.get('samples', 0)})" for f in slow) + "\n")


def forward(model, scenes, devices=("cpu", "cuda"), batches=(1, 10, 32), calls=200, onnx_dir=None):
    """The network's time per call and per scene at each batch size (median of `calls`)."""
    import numpy as np
    import torch
    sys.path.insert(0, str(ROOT / "apps/learn"))
    from traj import scene as S
    from traj import train as T
    net, data = T.load_model(model)
    grid = S.Grid(**data["grid"])
    lines = []
    with gzip.open(scenes, "rt", encoding="utf-8") as f:
        for line in f:
            lines.append(json.loads(line)["scene"])
            if len(lines) >= max(batches):
                break
    t0 = time.perf_counter()
    arrays = [S.tensorize(s, grid) for s in lines]
    tens_ms = 1000 * (time.perf_counter() - t0) / len(arrays)
    stack = {k: np.stack([np.asarray(a[k], dtype=np.float32) for a in arrays]) for k in S.INPUT_NAMES}
    rows = [["tensorize (CPU)", 1, f"{tens_ms:.2f}", f"{tens_ms:.2f}"]]

    def timed(fn, sync=lambda: None):
        for _ in range(10):
            fn()
        sync()
        ts = []
        for _ in range(calls):
            t = time.perf_counter()
            fn()
            sync()
            ts.append(time.perf_counter() - t)
        return 1000 * float(np.median(ts))

    for dev in devices:
        if dev == "cuda" and not torch.cuda.is_available():
            rows.append(["cuda", "-", "not available", ""])
            continue
        if dev == "cpu":
            torch.set_num_threads(1)
        n = net.to(dev).eval()
        sync = (lambda: torch.cuda.synchronize()) if dev == "cuda" else (lambda: None)
        for b in batches:
            inputs = [torch.from_numpy(stack[k][:b].copy()) for k in S.INPUT_NAMES]

            def call(inputs=inputs, b=b):
                with torch.no_grad():
                    x = [t.to(dev) for t in inputs]
                    traj, logits = n(*x)
                    return traj.cpu(), logits.cpu()
            ms = timed(call, sync)
            rows.append([f"torch {dev}" + (" (1 thread)" if dev == "cpu" else ", copies included"), b, f"{ms:.2f}", f"{ms / b:.3f}"])
    if onnx_dir:
        try:
            import onnxruntime as ort
            path = T.export(net.cpu(), Path(onnx_dir) / "model.onnx", [torch.from_numpy(stack[k][:2]) for k in S.INPUT_NAMES], grid)
            so = ort.SessionOptions()
            so.intra_op_num_threads, so.inter_op_num_threads = 1, 1
            sess = ort.InferenceSession(str(path), so, providers=["CPUExecutionProvider"])
            for b in batches:
                feeds = {k: stack[k][:b] for k in S.INPUT_NAMES}
                ms = timed(lambda feeds=feeds: sess.run(None, feeds))
                rows.append(["onnxruntime cpu (1 thread)", b, f"{ms:.2f}", f"{ms / b:.3f}"])
        except Exception as e:  # noqa: BLE001 - the table says why the row is missing
            rows.append(["onnxruntime", "-", f"failed: {e!r}"[:80], ""])
    return f"## policy network {model}\n\n" + md(["what", "batch", "ms per call (median)", "ms per scene"], rows) + "\n"


# ---- The fixed workloads ------------------------------------------------------------------------
def _sub(plan_in, out, pick):
    runs = json.loads(Path(plan_in).read_text(encoding="utf-8"))["runs"]
    sel = pick(runs)
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(json.dumps({"runs": sel}, indent=1), encoding="utf-8")
    return len(sel)


def measure(args):
    data, out = Path(args.data_root), Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    py = str(Path(args.python or data / "apps/learn/.venv-cuda/Scripts/python.exe"))
    steps_file = out / "steps.json"
    steps = json.loads(steps_file.read_text(encoding="utf-8")) if steps_file.exists() else {}
    sim_out = data / "apps/sim/out"
    traj_runs = data / "apps/learn/runs/traj"
    n_a = _sub(sim_out / "s94-dagger/plan-a.json", out / "plan-a20.json", lambda r: r[:20])
    n_e = _sub(sim_out / "s94-eval/plan-r2.json", out / "plan-r2u.json", lambda r: [x for x in r if x["policy"] == "r2u-100k"])
    print(f"plans: plan-a first {n_a} runs, r2u-100k closed loop {n_e} runs", flush=True)
    cl = [sys.executable, str(ROOT / "apps/sim/python/closed_loop.py"), "run", "--exe", args.exe, "--provider", str(Path(args.provider or sim_out / "provider-12bd984/map_lane_provider.dll")),
          "--no-resident-provider", "--python", py, "--cwd", str(data)]

    def step(name, cmd, cwd=None, log=None):
        if name in steps:
            print(f"{name}: done ({steps[name]['wall_s']:.0f} s)", flush=True)
            return
        print(f"{time.strftime('%H:%M:%S')} {name}: {' '.join(cmd)}", flush=True)
        t = time.time()
        with open(log or out / f"{name}.log", "w", encoding="utf-8") as f:
            code = subprocess.run(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT).returncode
        steps[name] = {"wall_s": time.time() - t, "exit": code}
        steps_file.write_text(json.dumps(steps, indent=1), encoding="utf-8")
        print(f"{name}: exit {code}, {steps[name]['wall_s']:.0f} s", flush=True)

    step("a20-j10", cl + ["--plan", str(out / "plan-a20.json"), "--out", str(out / "a20-j10"), "--jobs", "10"])
    step("a20-j1", cl + ["--plan", str(out / "plan-a20.json"), "--out", str(out / "a20-j1"), "--jobs", "1"])
    step("r2u-j10", cl + ["--plan", str(out / "plan-r2u.json"), "--out", str(out / "r2u-j10"), "--jobs", "10"])
    learn = ROOT / "apps/learn"
    for name, extra in (("train-host", []), ("train-device", ["--gpu-data-mib", "6144"])):
        run = out / name
        run.mkdir(parents=True, exist_ok=True)
        for f in ("run.json", "split.json"):
            if not (run / f).exists():
                shutil.copy(traj_runs / "s94" / f, run / f)
        dmon = None
        if name not in steps and shutil.which("nvidia-smi"):
            dmon = subprocess.Popen(["nvidia-smi", "dmon", "-s", "um", "-o", "T"], stdout=open(out / f"{name}-dmon.log", "w"), stderr=subprocess.STDOUT)
        try:
            step(name, [py, "-m", "traj", "train", "--run", str(run), "--name", "prof-r2u", "--size", "100k", "--head", "single", "--plan", "check",
                        "--epochs", "3", "--minutes", "12", "--profile"] + extra, cwd=learn)
        finally:
            if dmon:
                dmon.terminate()
    step("cache", [py, "-m", "traj", "cache", "--src", str(out / "a20-j1"), "--out", str(out / "cache-a20"), "--lane-chunks", "64"], cwd=learn)
    scenes = next(iter(sorted((out / "r2u-j10").glob("*/policy_scenes.jsonl.gz"))), None)
    if scenes:
        step("forward", [py, str(Path(__file__).resolve()), "forward", "--model", str(traj_runs / "s94/entries/r2u-100k/model.pt"), "--scenes", str(scenes),
                         "--onnx-dir", str(out / "onnx"), "--md", str(out / "forward.md")])
    report(out, steps)


def report(out, steps):
    out = Path(out)
    parts = ["# Where the time goes (profile_chain.py measure)", "", md(["stage", "wall s", "exit"], [[k, f"{v['wall_s']:.0f}", v["exit"]] for k, v in steps.items()]), ""]
    for name in ("a20-j10", "a20-j1", "r2u-j10"):
        if (out / name).exists():
            parts.append(runs_report(load_runs(out / name), name))
    for name in ("train-host", "train-device"):
        p = out / name / "entries/prof-r2u/train.json"
        if p.exists():
            parts.append(train_report(p).replace("## training", f"## {name}:", 1))
    if (out / "cache-a20/timing.json").exists():
        parts.append(cache_report(out / "cache-a20"))
    if (out / "forward.md").exists():
        parts.append((out / "forward.md").read_text(encoding="utf-8"))
    (out / "report.md").write_text("\n".join(parts), encoding="utf-8")
    print("\n".join(parts))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("runs")
    r.add_argument("batches", nargs="+")
    r.add_argument("--plan", default=None, help="only this plan's runs")
    t = sub.add_parser("train")
    t.add_argument("train_json")
    c = sub.add_parser("cache")
    c.add_argument("folder")
    f = sub.add_parser("forward")
    f.add_argument("--model", required=True)
    f.add_argument("--scenes", required=True)
    f.add_argument("--devices", default="cpu,cuda")
    f.add_argument("--batches", default="1,10,32")
    f.add_argument("--calls", type=int, default=200)
    f.add_argument("--onnx-dir", default=None)
    f.add_argument("--md", default=None)
    m = sub.add_parser("measure")
    m.add_argument("--exe", required=True)
    m.add_argument("--out", required=True)
    m.add_argument("--data-root", default=str(ROOT), help="the tree with apps/sim/out and apps/learn/runs (plans, maps, models, s94 split)")
    m.add_argument("--provider", default=None)
    m.add_argument("--python", default=None, help="the policies' and traj's Python (default <data root>/apps/learn/.venv-cuda)")
    args = p.parse_args(argv)
    if args.cmd == "runs":
        names = {x["name"] for x in json.loads(Path(args.plan).read_text(encoding="utf-8"))["runs"]} if args.plan else None
        for b in args.batches:
            print(runs_report(load_runs(b, names), b))
    elif args.cmd == "train":
        print(train_report(args.train_json))
    elif args.cmd == "cache":
        print(cache_report(args.folder))
    elif args.cmd == "forward":
        text = forward(args.model, args.scenes, tuple(args.devices.split(",")), tuple(int(x) for x in args.batches.split(",")), args.calls, args.onnx_dir)
        print(text)
        if args.md:
            Path(args.md).write_text(text, encoding="utf-8")
    else:
        if os.name == "nt" and subprocess.run(["tasklist", "/FI", "IMAGENAME eq eurotrucks2.exe"], capture_output=True, text=True).stdout.count("eurotrucks2.exe"):
            raise SystemExit("measure: eurotrucks2.exe is running; the fixed workloads are for a closed game")
        measure(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
