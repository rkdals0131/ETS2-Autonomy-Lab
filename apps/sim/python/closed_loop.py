"""Closed loop evaluation of trajectory policies against the rule teacher (README "닫힌 고리 평가").

  closed_loop.py plan    --maps <dir> --out <plan.json> --policies teacher,teacher_b,replay,route_cv,rule_stop,
                         rule_stop_nolights,net=<model.pt>[,net2=<model.pt>] [--net-args "--score on"]
                         [city_batch.py plan's options]
  closed_loop.py run     --plan <plan.json> --out <dir> [--jobs 10] [--exe <sim_city.exe>] [--provider <dll>] [--no-resident-provider]
  closed_loop.py summary --out <dir> [--plan <plan.json>]

Every base run (city_batch.py plan: strip, route, start lane, seed, options) once per policy, in
<out>/<base>__<policy>. teacher and teacher_b: the stack drives (twice, for the run-to-run spread);
replay: the teacher run's own driven path through --traj-policy (the harness check); the others:
traj_policy.py's policies. teacher runs first, the rest after. A run with metrics.json is done.
run appends one line per finished run to <out>/run_times.jsonl (start and end in epoch seconds, seen
every 0.5 s; the jobs running when it started; the episode's gzip) and prints each phase's wall time,
mean run and mean concurrency (profile_chain.py).

summary: per policy the end reasons, collisions, red light crossings, finished runs (arrived, or the
strip's end on a route without a destination: left_strip; lane_end, where the stack stops), the deadlocks (standing, stuck,
timeout), travel time on the runs both the policy and the teacher finished, comfort from
episode.jsonl (0.2 s: longitudinal jerk, lateral acceleration v x yaw rate, lateral jerk; p95 over
the moving rows, the episode's largest), the per strip table and the pairs with the teacher. Writes
summary.json and summary.md in <out>.
"""
from __future__ import annotations

import argparse
import collections
import concurrent.futures
import gzip
import json
import math
import os
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import city_batch as CB  # noqa: E402
import profile_chain as PC  # noqa: E402

ROOT = CB.ROOT
PY = ROOT / "apps/learn/.venv-cuda/Scripts/python.exe"
TEACHERS = ("teacher", "teacher_b")
LABELLED = ("dagger", "shift")      # on-policy data: samples where the stack drove the whole future
FINISHED = ("arrived", "left_strip", "lane_end")


def finished(r):
    """Arrived; the lane end (the stack stops there); off the strip's end only on a route without a destination."""
    return r["end"] in ("arrived", "lane_end") or (r["end"] == "left_strip" and r["route_kind"] == "turn")
DEADLOCK = ("standing", "stuck", "timeout")


def _policies(text):
    out = []
    for part in filter(None, text.split(",")):
        name, _, model = part.partition("=")
        out.append({"name": name, "model": str(Path(model).resolve()) if model else None})
    return out


def plan(args):
    base = json.loads(Path(args.from_plan).read_text(encoding="utf-8"))["runs"] if args.from_plan else CB.plan(args)
    runs = []
    for b in base:
        for p in _policies(args.policies):
            extra = shlex.split(args.policy_sim_args) if args.policy_sim_args and p["name"] not in TEACHERS else []
            runs.append({**b, "args": list(b["args"]) + extra, "base": b["name"], "name": f"{b['name']}__{p['name']}", "policy": p["name"],
                         "model": p["model"], "phase": 0 if p["name"] in TEACHERS else 1, "dump": args.dump, "policy_args": args.policy_args,
                         **({"net_args": args.net_args} if args.net_args else {}), **({"mppi_args": args.mppi_args} if args.mppi_args else {})})
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps({"runs": runs}, indent=1), encoding="utf-8")
    print(f"{len(base)} base runs x {len(_policies(args.policies))} policies = {len(runs)} runs")


def policy_command(r, out, python):
    script = ROOT / "apps/sim/python/traj_policy.py"
    head = f'"{python}" -E "{script}"'
    p = r["policy"]
    dump = f' --dump "{(out / r["name"] / "policy_scenes.jsonl.gz").resolve()}"' if r.get("dump") else ""
    dump += f' {r["policy_args"]}' if r.get("policy_args") and p.startswith(LABELLED) else ""
    if p == "replay":
        return f'{head} replay --teacher "{(out / (r["base"] + "__teacher")).resolve()}"{dump}'
    if p == "route_cv":
        return f"{head} route_cv{dump}"
    if p == "rule_stop":
        return f"{head} rule_stop{dump}"
    if p == "rule_stop_nolights":
        return f"{head} rule_stop --ignore-lights{dump}"
    if p == "shift":
        return f"{head} dagger --seed {r['seed']} --shift{dump}"
    if p.startswith("dagger") and r.get("model"):
        return f'{head} dagger --seed {r["seed"]} --model "{r["model"]}"{dump}'
    if p.startswith("mppi"):
        log = f' --log "{(out / r["name"] / "mppi.jsonl.gz").resolve()}"'
        return f'{head} mppi{log}{dump}{" " + r["mppi_args"] if r.get("mppi_args") else ""}'
    if r.get("model"):
        net_args = f' {r["net_args"]}' if r.get("net_args") else ""
        return f'{head} net --model "{r["model"]}"{dump}{net_args}'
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

    def close(self):
        for p in self.procs.values():
            if p.poll() is None:
                p.kill()
                p.wait()


def run(args):
    runs = json.loads(Path(args.plan).read_text(encoding="utf-8"))["runs"]
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    exe = str((ROOT / args.exe).resolve())
    common = ["--provider", str((ROOT / args.provider).resolve()), "--game", args.game] + (repo_commit(exe) or [])
    flags = subprocess.BELOW_NORMAL_PRIORITY_CLASS if os.name == "nt" else 0
    cwd = args.cwd or ROOT
    providers = Providers(str((ROOT / args.provider).resolve()), args.game, cwd, out, flags) if args.resident_provider else None
    zipper = concurrent.futures.ThreadPoolExecutor(max_workers=2)
    try:
        for phase in (0, 1):
            todo = [r for r in runs if r["phase"] == phase and not (out / r["name"] / "metrics.json").exists()]
            print(f"phase {phase}: {len(todo)} to run, {args.jobs} at a time", flush=True)
            active, times, zipping = [], [], []
            while todo or active or zipping:
                while todo and len(active) < args.jobs:
                    r = todo.pop(0)
                    d = out / r["name"]
                    if d.exists():
                        shutil.rmtree(d)
                    if r["phase"] == 1 and r["policy"] == "replay" and not (out / (r["base"] + "__teacher") / "metrics.json").exists():
                        continue
                    slot = min(set(range(args.jobs)) - {a[5] for a in active})
                    cmd = [exe] + r["args"] + common + ["--out", str(d)] + (["--provider-pipe", providers.pipe(slot)] if providers else [])
                    if r["policy"] not in TEACHERS:
                        cmd += ([] if r["policy"].startswith(LABELLED) else ["--no-samples"]) + ["--traj-policy", policy_command(r, out, args.python)]
                    f = open(out / f"{r['name']}.log", "w", encoding="utf-8")
                    started = time.time()
                    active.append((r, subprocess.Popen(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, env=CB._env(), creationflags=flags), f,
                                   started, len(active) + 1, slot))
                time.sleep(0.5)
                still = []
                for r, p, f, started, jobs, slot in active:
                    if p.poll() is None:
                        still.append((r, p, f, started, jobs, slot))
                        continue
                    f.close()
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
        zipper.shutdown(wait=True)
        if providers:
            providers.close()


def comfort(folder):
    """Longitudinal jerk, lateral acceleration and lateral jerk from episode.jsonl(.gz) rows moving over 1 m/s."""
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
            rows.append([r["t"]] + r["ego"][2:5])
    if len(rows) < 3:
        return None
    a = np.asarray(rows)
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
    return {"jerk_p95": q(jerk[moving]), "jerk_max": float(np.abs(jerk[moving]).max()),
            "lat_acc_p95": q(lat[moving]), "lat_acc_max": float(np.abs(lat[moving]).max()),
            "lat_jerk_p95": q(lat_jerk[m2]) if m2.any() else 0.0}


def load(out, runs):
    rows = []
    for r in runs:
        d = Path(r["dir"]) if r.get("dir") else out / r["name"]
        if not (d / "metrics.json").exists():
            continue
        m = json.loads((d / "metrics.json").read_text(encoding="utf-8"))
        rows.append({"name": r["name"], "base": r["base"], "strip": r["strip"], "route_kind": r["route_kind"], "seed": r["seed"],
                     "policy": r["policy"], "end": m.get("end_reason"), "sim_s": m.get("sim_s", 0.0), "distance_m": m.get("distance_m", 0.0),
                     "collisions": m.get("collisions", 0), "reds": m.get("red_violations", 0),
                     "policy_ms": (m.get("policy") or {}).get("ms"), "policy_calls": (m.get("policy") or {}).get("calls"),
                     "comfort": comfort(d)})
    return rows


def aggregate(rows, teacher_by_base):
    n = len(rows)
    ends = collections.Counter(r["end"].split(":")[0] for r in rows)
    fin = [r for r in rows if finished(r)]
    both = [(r, teacher_by_base[r["base"]]) for r in fin if r["base"] in teacher_by_base and finished(teacher_by_base[r["base"]])]
    c = [r["comfort"] for r in rows if r["comfort"]]
    mean = lambda k: float(np.mean([x[k] for x in c])) if c else float("nan")  # noqa: E731
    return {"runs": n, "ends": dict(ends), "finished": len(fin), "collisions": sum(r["collisions"] for r in rows),
            "collision_runs": sum(1 for r in rows if r["collisions"]), "red_runs": sum(1 for r in rows if r["reds"]),
            "reds": sum(r["reds"] for r in rows), "deadlocks": sum(ends[k] for k in DEADLOCK),
            "distance_km": sum(r["distance_m"] for r in rows) / 1000, "sim_h": sum(r["sim_s"] for r in rows) / 3600,
            "both_finished": len(both), "time_ratio": float(np.mean([r["sim_s"] / max(1e-6, t["sim_s"]) for r, t in both])) if both else float("nan"),
            "jerk_p95": mean("jerk_p95"), "lat_acc_p95": mean("lat_acc_p95"), "lat_acc_max": mean("lat_acc_max"), "lat_jerk_p95": mean("lat_jerk_p95")}


def pairs(rows, teacher_by_base):
    """Per policy against the teacher on the same base run: same end, |time| and |distance| differences."""
    out = {}
    for pol in sorted({r["policy"] for r in rows} - {"teacher"}):
        ps = [(r, teacher_by_base[r["base"]]) for r in rows if r["policy"] == pol and r["base"] in teacher_by_base]
        if not ps:
            continue
        same = sum(1 for r, t in ps if r["end"] == t["end"])
        dt = [abs(r["sim_s"] - t["sim_s"]) for r, t in ps if r["end"] == t["end"]]
        dd = [abs(r["distance_m"] - t["distance_m"]) for r, t in ps if r["end"] == t["end"]]
        out[pol] = {"pairs": len(ps), "same_end": same, "dt_median_s": float(np.median(dt)) if dt else float("nan"),
                    "dt_max_s": float(max(dt)) if dt else float("nan"), "dd_median_m": float(np.median(dd)) if dd else float("nan"),
                    "same_collisions": sum(1 for r, t in ps if bool(r["collisions"]) == bool(t["collisions"])),
                    "same_reds": sum(1 for r, t in ps if r["reds"] == t["reds"]),
                    "differ": [[r["base"], t["end"], r["end"], round(t["sim_s"], 1), round(r["sim_s"], 1)] for r, t in ps if r["end"] != t["end"]][:40]}
    return out


def summary(args):
    out = Path(args.out)
    runs = json.loads(Path(args.plan or out / "plan.json").read_text(encoding="utf-8"))["runs"]
    rows = load(out, runs)
    teacher_by_base = {r["base"]: r for r in rows if r["policy"] == "teacher"}
    pols = [p for p in dict.fromkeys(r["policy"] for r in runs)]
    agg = {p: aggregate([r for r in rows if r["policy"] == p], teacher_by_base) for p in pols}
    strips = sorted({r["strip"] for r in rows})
    by_strip = {s: {p: aggregate([r for r in rows if r["policy"] == p and r["strip"] == s], teacher_by_base) for p in pols} for s in strips}
    pr = pairs(rows, teacher_by_base)
    (out / "summary.json").write_text(json.dumps({"policies": agg, "strips": by_strip, "pairs": pr, "rows": rows}, indent=1), encoding="utf-8")
    f = lambda x, n=2: "-" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{n}f}"  # noqa: E731
    lines = ["| policy | runs | finished | collisions (runs) | red crossings (runs) | deadlock | other ends | km | time / teacher | jerk p95 | lat acc p95 / max | lat jerk p95 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for p in pols:
        a = agg[p]
        other = {k: v for k, v in a["ends"].items() if k not in ("arrived", "lane_end") + DEADLOCK + ("collision",)}
        lines.append(f"| {p} | {a['runs']} | {a['finished']} | {a['collisions']} ({a['collision_runs']}) | {a['reds']} ({a['red_runs']}) | {a['deadlocks']} | "
                     f"{', '.join(f'{k} {v}' for k, v in sorted(other.items())) or '-'} | {f(a['distance_km'], 1)} | {f(a['time_ratio'])} ({a['both_finished']}) | "
                     f"{f(a['jerk_p95'])} | {f(a['lat_acc_p95'])} / {f(a['lat_acc_max'])} | {f(a['lat_jerk_p95'])} |")
    lines += ["", "| strip | " + " | ".join(pols) + " |", "|---|" + "---|" * len(pols)]
    for s in strips:
        cells = [f"{by_strip[s][p]['finished']}/{by_strip[s][p]['runs']} c{by_strip[s][p]['collision_runs']} r{by_strip[s][p]['red_runs']} d{by_strip[s][p]['deadlocks']}" for p in pols]
        lines.append(f"| {s} | " + " | ".join(cells) + " |")
    lines += ["", "| policy vs teacher | pairs | same end | |dt| median / max s (same end) | |dd| median m | same collision | same reds |", "|---|---|---|---|---|---|---|"]
    for p, v in pr.items():
        lines.append(f"| {p} | {v['pairs']} | {v['same_end']} | {f(v['dt_median_s'], 1)} / {f(v['dt_max_s'], 1)} | {f(v['dd_median_m'], 1)} | {v['same_collisions']} | {v['same_reds']} |")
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
    a.add_argument("--policy-args", default="", help="more traj_policy.py arguments of the dagger and shift runs")
    a.add_argument("--net-args", default="", help="more traj_policy.py arguments of the net runs (--score auto|on|off)")
    a.add_argument("--mppi-args", default="", help="more traj_policy.py arguments of the mppi runs (--samples, --device)")
    a.add_argument("--policy-sim-args", default="", help="more sim_city arguments of the policy runs (the teacher's stay as planned), "
                   "e.g. the decision period and the scene's reach: \"--sample-every 0.1 --route-ahead 250 --lane-radius 150 --object-radius 120\"")
    a.add_argument("--auto-share", type=float, default=0.0)
    a.add_argument("--lanes", default="first", choices=["all", "first"])
    a.add_argument("--turns", default="all", choices=["all", "none"])
    a.add_argument("--seconds", type=float, default=600)
    a.add_argument("--extra", action="append")
    a.add_argument("--traffic-per-route", action="store_true")
    a.add_argument("--paired", action="store_true")
    r = sub.add_parser("run")
    r.add_argument("--plan", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--jobs", type=int, default=10)
    r.add_argument("--exe", default="apps/sim/build/sim_city.exe")
    r.add_argument("--provider", default="bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll")
    r.add_argument("--game", default=CB.DEFAULT_GAME)
    r.add_argument("--python", default=str(PY), help="the policies' Python (numpy; torch for net)")
    r.add_argument("--cwd", default=None, help="the simulator's working folder: the plan's relative paths (maps, dotnet) resolve there")
    r.add_argument("--resident-provider", action=argparse.BooleanOptionalAction, default=True,
                   help="one provider per job slot for all its runs (the --provider build must have --serve); the same lane files as a provider per run. "
                   "--no-resident-provider: a provider per run (a build without --serve, e.g. provider-12bd984)")
    s = sub.add_parser("summary")
    s.add_argument("--out", required=True)
    s.add_argument("--plan", default=None)
    args = p.parse_args(argv)
    args.draw_seed = int(getattr(args, "draw_seed", 1) or 1)
    {"plan": plan, "run": run, "summary": summary}[args.cmd](args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
