"""Parallel sim_city batches (S42, README "경로 띠와 병렬 배치").

  city_batch.py plan    --maps <dir> --out <plan.json> [--strips a,b] [--seeds 1-3] [--auto-share 0.5]
                        [--lanes all|first] [--turns all|none] [--seconds 900] [--extra "<strip>=<args>"]
                        [--skip <turn route>,<turn route>] [--traffic-per-route] [--paired] [--common-args "<args>"]
  city_batch.py run     --plan <plan.json> --out <batch dir> [--jobs 2] [--minutes 80] [--priority below_normal]
                        [--gzip-episode] [--drop-samples]
  city_batch.py summary --out <batch dir> [--plan <plan.json>]

plan: the runs of the strips' <name>.strip.json (city_strips.py) in <maps>: each strip's route (own
path or a game route) from every start lane of its first road, each turn-off route (--no-goal), times
the seeds; on strips with more than one lane the share --auto-share of them with --overtake auto (a
seeded draw; 1: all auto, with --paired each run once with confirm and once with auto). The
samples' map name is the strip's, so traj's split keeps a strip and seed on one side.

run: --jobs processes at a time (default 2, below normal priority; sim_city's provider child gets the
same class), each run in <out>/<name> with its log <out>/<name>.log. A run is done when its
metrics.json exists; a rerun skips those and starts the others again from scratch (their folders are
removed first). --minutes stops launching new runs after that much wall time (the rest is left for a
later run of the same command). Seed-major order, so a cut batch still covers every strip.
--gzip-episode gzips episode.jsonl (city_render.py's input) when a run ends; --drop-samples deletes samples.jsonl (S54).

summary: per run and per group (strip, route kind, start lane, overtake) the end reasons, real-time
factor, samples and the samples taken during a lane change (ego.lane_change.state not none), split by
the planner's reason in the decision text ("lane change left (route): ..."). Writes summary.json and
summary.md in <out>.
"""
from __future__ import annotations

import argparse
import collections
import gzip
import tempfile
from functools import wraps
import json
import os
import random
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

from city_strips import DEFAULT_GAME, DEFAULT_PROVIDER, ROOT
sys.path.insert(0, str(ROOT / "tools"))


def _seeds(text: str) -> list[int]:
    out = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def plan(args) -> list[dict]:
    maps = Path(args.maps)
    wanted = set(args.strips.split(",")) if args.strips else None
    extra: dict[str, list[str]] = {}
    for e in args.extra or []:
        k, v = e.split("=", 1)
        extra[k] = v.split()
    skip = set(filter(None, (getattr(args, "skip", None) or "").split(",")))
    runs = []
    rng = random.Random(args.draw_seed)
    for f in sorted(maps.glob("*.strip.json")):
        s = json.loads(f.read_text(encoding="utf-8"))
        if wanted and s["name"] not in wanted:
            continue
        starts = s.get("lane_starts") or [None]
        routes = [("own", s["route"], [])]
        if args.turns == "all":
            routes += [(t["name"].split("-")[-1], t["route"], ["--no-goal"]) for t in s.get("turn_routes", [])
                       if t["name"] not in skip]
        base = ["--graph", s["graph"], "--map-name", s["name"]]
        if s.get("junctions"):
            base += ["--junctions", s["junctions"]]
        if s.get("signals"):
            base += ["--signals", s["signals"]]
        if s.get("static_world"):
            base += ["--static-world", s["static_world"]]
        for base_seed in _seeds(args.seeds):
            for ri, (kind, route, opts) in enumerate(routes):
                # --traffic-per-route: each route its own traffic (seed 1000 x seed + route index), so a turn
                # route does not repeat the own route's first part in the same traffic.
                seed = base_seed * 1000 + ri if getattr(args, "traffic_per_route", False) else base_seed
                for li, start in enumerate(starts[:1] if args.lanes == "first" else starts):
                    lane_tag = f"l{li}" if len(starts) > 1 else "l0"
                    run_args = base + ["--route", route, "--seed", str(seed), "--seconds", str(args.seconds)] + opts + extra.get(s["name"], [])
                    run_args += (getattr(args, "common_args", None) or "").split()   # every run's (e.g. --junction-paths --turn-conflicts)
                    if start is not None and len(starts) > 1:
                        run_args += ["--start", ",".join(str(v) for v in start)]
                    modes = ["confirm"]
                    multi = s.get("max_lanes", 1) > 1
                    if multi and args.auto_share >= 1:
                        modes = ["confirm", "auto"] if getattr(args, "paired", False) else ["auto"]
                    elif multi and rng.random() < args.auto_share:
                        modes = ["auto"]
                    for mode in modes:
                        name = f"{s['name'].removeprefix('s42-')}-{kind}-{lane_tag}-{mode}-s{seed}"
                        runs.append({"name": name, "strip": s["name"], "route_kind": "own" if kind == "own" else "turn",
                                     "turn": kind, "lane": li, "overtake": mode, "seed": seed, "base_seed": base_seed,
                                     "args": run_args + (["--overtake", "auto"] if mode == "auto" else [])})
    # Seed-major, then a fixed shuffle: a batch cut by --minutes still covers every strip.
    order = random.Random(7)
    runs.sort(key=lambda r: (r["base_seed"], order.random()))
    return runs


def _env() -> dict:
    env = dict(os.environ)
    lib = ROOT / ".pixi/envs/default/Library/bin"
    env["PATH"] = f"{lib};{env.get('PATH', '')}"
    return env


def episode_metrics(folder):
    path = folder / "metrics.json"
    if not path.is_file():
        return None
    metrics = json.loads(path.read_text(encoding="utf-8"))
    reason = metrics["end_reason"]
    if reason.startswith(("policy_error:", "provider_error:")):
        raise RuntimeError(f"{path}: {reason}. Keep this failed run separate and rerun in a new output folder.")
    return metrics


def batch_output(run):
    @wraps(run)
    def execute(args):
        if not getattr(args, 'summary_only', False):
            return run(args)
        # Only disposable data created by this invocation is removed.
        from copy import copy
        args = copy(args)
        root = Path(args.out).resolve()
        root.mkdir(parents=True, exist_ok=True)
        if any((root / filename).exists() for filename in ("episodes.jsonl", "summary.json", "summary.md", "inputs.json")):
            raise FileExistsError("기존 요약이 있습니다. 새 출력 경로를 지정하세요.")
        with tempfile.TemporaryDirectory(dir=root, prefix='batch-') as scratch:
            args.out = scratch
            args.summary_root = Path(scratch).resolve()
            result = run(args)
            for name in ("summary.json", "summary.md", "inputs.json"):
                source = args.summary_root / name
                if source.exists():
                    source.rename(root / name)
            return result
    return execute


def development_runs(args):
    from catalog.development import read_plan
    return read_plan(args.plan)['runs']


def check_run_names(runs):
    for run in runs:
        name = run['name']
        if Path(name).name != name or name in ('', '.', '..'):
            raise ValueError('Expected a run directory name')


def start_history(runs):
    from run_history import Batch
    check_run_names(runs)
    return Batch('city_dev')


def release_details(root, name):
    # The caller supplies only the private TemporaryDirectory of a summary-only run.
    folder = root/name
    if folder.is_dir() and folder.resolve().parent == root:
        shutil.rmtree(folder)
    (root/(name+'.log')).unlink(missing_ok=True)


def record_run(history, args, run, started, code, failed=False):
    folder = Path(args.out).resolve()/run['name']
    try:
        m = json.loads((folder/'metrics.json').read_text(encoding='utf8'))
    except (OSError, ValueError):
        m = {}
    metrics = {k:m[k] for k in ('end_reason','sim_s','distance_m','collisions','red_violations',
                                  'acc_emergencies','seed','execution','drive_events') if k in m}
    import driving_quality
    metrics["quality"] = driving_quality.episode(m)
    if "toll" in m:
        metrics["toll"] = driving_quality.toll_result(m["toll"])
    if "injections" in m:
        metrics["injections"] = m["injections"]
    for key in ("all_zero", "edge_events_5cm", "speed_samples"):
        if key in m.get("policy", {}):
            metrics[key] = m["policy"][key]
    if 'gate_frames' in m.get('policy', {}):
        metrics['gate_frames'] = m['policy']['gate_frames']
        metrics['age_ms'] = m['policy'].get('age_ms', {})
        metrics['dropped'] = m['policy'].get('dropped', 0)
    if getattr(args, "summary_only", False):
        with (args.summary_root.parent / "episodes.jsonl").open("a", encoding="utf8") as summary:
            summary.write(json.dumps(dict(name=run["name"], **metrics), ensure_ascii=False)+"\n")
    error = ''
    if code or failed or not metrics.get('end_reason') or m.get('end_reason','').startswith(('policy_error:', 'provider_error:')):
        error = m.get('end_reason') or f'exit {code}'
        try:
            with (folder.parent/(run['name']+'.log')).open('rb') as log:
                log.seek(max(0,log.seek(0,2)-2048))
                error += '\n'+log.read().decode('utf8','replace')
        except OSError:
            pass
    history.record(start=round(started,3), seconds=round(time.time()-started,3),
                   run=run, metrics=metrics, error=error, exit=code,
                   mode=getattr(args,'view',None) or 'headless',
                   folder=None if getattr(args,'summary_only',False) else str(folder))


@batch_output
def run(args) -> int:
    runs = development_runs(args)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    exe = str((ROOT / args.exe).resolve())
    common = ["--provider", str((ROOT / args.provider).resolve()), "--game", args.game]
    flags = subprocess.BELOW_NORMAL_PRIORITY_CLASS if args.priority == "below_normal" and os.name == "nt" else 0
    todo = [r for r in runs if episode_metrics(out / r["name"]) is None]
    history = start_history(runs)
    failed = False
    print(f"{len(runs)} runs, {len(runs) - len(todo)} done, {len(todo)} to run, {args.jobs} at a time", flush=True)
    started = time.monotonic()
    active: list[tuple[dict, subprocess.Popen, float, object]] = []
    log = open(out / "batch.log", "a", encoding="utf-8")
    log.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} start: {len(todo)} to run, jobs {args.jobs}, minutes {args.minutes}\n")
    while todo or active:
        while todo and len(active) < args.jobs and (args.minutes is None or time.monotonic() - started < args.minutes * 60):
            r = todo.pop(0)
            d = out / r["name"]
            if d.exists():
                shutil.rmtree(d)
            f = open(out / f"{r['name']}.log", "w", encoding="utf-8")
            cmd = [exe] + r["args"] + common + ["--out", str(d)]
            p = subprocess.Popen(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT, env=_env(), creationflags=flags)
            active.append((r, p, time.time(), f))
        if args.minutes is not None and time.monotonic() - started >= args.minutes * 60 and todo and not active:
            break
        time.sleep(1.0)
        still = []
        for r, p, t0, f in active:
            if p.poll() is None:
                still.append((r, p, t0, f))
                continue
            f.close()
            # This runner forwards only the city simulator arguments, not a trajectory policy.
            case = {k: r[k] for k in ('name','args','strip','route_kind','case','seed','study') if k in r}
            record_run(history, args, case, t0, p.returncode)
            line = ""
            try:
                line = next((l for l in (out / f"{r['name']}.log").read_text(encoding="utf-8", errors="replace").splitlines() if l.startswith("End:")), "")
            except OSError:
                pass
            if getattr(args, 'summary_only', False):
                release_details(args.summary_root, r['name'])
            elif args.gzip_episode and (out / r["name"] / "episode.jsonl").exists():
                # episode.jsonl is for city_render.py only: gzip it (about a third of a run's bytes).
                src = out / r["name"] / "episode.jsonl"
                with src.open("rb") as fi, gzip.open(str(src) + ".gz", "wb", compresslevel=6) as fo:
                    shutil.copyfileobj(fi, fo)
                src.unlink()
            if args.drop_samples and not getattr(args,'summary_only',False):
                # The learning samples are not wanted (a batch for the run's measures).
                (out / r["name"] / "samples.jsonl").unlink(missing_ok=True)
            failed |= p.returncode != 0
            msg = f"{time.strftime('%H:%M:%S')} {r['name']}: exit {p.returncode}, {time.time() - t0:.0f} s; {line}"
            print(msg, flush=True)
            log.write(msg + "\n")
            log.flush()
        active = still
    left = len(todo)
    log.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} stop: {left} not started, {time.monotonic() - started:.0f} s\n")
    log.close()
    print(f"stopped after {(time.monotonic() - started) / 60:.1f} min, {left} runs not started", flush=True)
    return int(failed)


LC_STATE = re.compile(r'"lane_change":\{"side":(-?\d+),"state":"(\w+)"\}')
DECISION = re.compile(r'"decision":"([^"]*)"')
REASON = re.compile(r"lane change (left|right) \(([^)]*)\)")


def count_samples(path: Path) -> dict:
    c = collections.Counter()
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            c["samples"] += 1
            m = LC_STATE.search(line)
            state = m.group(2) if m else "none"
            if state == "none":
                continue
            c["lane_change"] += 1
            c[f"state:{state}"] += 1
            d = DECISION.search(line)
            r = REASON.search(d.group(1)) if d else None
            c[f"reason:{r.group(2) if r else 'other'}"] += 1
    return dict(c)


def summary(args) -> int:
    out = Path(args.out)
    plan_runs = {}
    if args.plan:
        plan_runs = {r["name"]: r for r in json.loads(Path(args.plan).read_text(encoding="utf-8"))["runs"]}
    rows = []
    for m in sorted(out.glob("*/metrics.json")):
        d = m.parent
        metrics = episode_metrics(d)
        r = plan_runs.get(d.name, {"name": d.name})
        c = count_samples(d / "samples.jsonl") if (d / "samples.jsonl").exists() else {}
        lc = metrics.get("lateral", {}).get("lane_changes", {})
        rows.append({**{k: r.get(k) for k in ("name", "strip", "route_kind", "turn", "lane", "overtake", "seed")},
                     "end": metrics.get("end_reason"), "sim_s": metrics.get("sim_s"), "wall_s": metrics.get("wall_s"),
                     "realtime": metrics.get("realtime_factor"), "distance_m": metrics.get("distance_m"),
                     "collisions": metrics.get("collisions"), "changes_started": lc.get("started", 0), "changes_done": lc.get("done", 0),
                     **c})
    def agg(keys):
        g = collections.OrderedDict()
        for row in rows:
            k = tuple(row.get(x) for x in keys)
            a = g.setdefault(k, collections.Counter())
            a["runs"] += 1
            a[f"end:{row['end']}"] += 1
            for f in ("sim_s", "wall_s", "samples", "lane_change", "changes_started", "changes_done", "collisions"):
                a[f] += row.get(f) or 0
            for f, v in row.items():
                if f.startswith("reason:") or f.startswith("state:"):
                    a[f] += v
        return g
    total = agg([])[()] if rows else collections.Counter()
    result = {"runs": rows, "total": dict(total),
              "by_strip_kind": {"/".join(map(str, k)): dict(v) for k, v in agg(["strip", "route_kind", "overtake"]).items()},
              "by_overtake": {"/".join(map(str, k)): dict(v) for k, v in agg(["overtake"]).items()},
              "by_route_kind": {"/".join(map(str, k)): dict(v) for k, v in agg(["route_kind"]).items()}}
    (out / "summary.json").write_text(json.dumps(result, indent=1), encoding="utf-8", newline="\n")
    lines = ["| group | runs | ends | sim h | wall min | real time x | samples | lane change rows | % | by reason |", "|---|---|---|---|---|---|---|---|---|---|"]
    def line(name, a):
        ends = ", ".join(f"{k[4:]} {v}" for k, v in sorted(a.items()) if k.startswith("end:"))
        reasons = ", ".join(f"{k[7:]} {v}" for k, v in sorted(a.items()) if k.startswith("reason:"))
        rt = a["sim_s"] / a["wall_s"] if a["wall_s"] else 0
        pct = 100 * a["lane_change"] / a["samples"] if a["samples"] else 0
        return f"| {name} | {a['runs']} | {ends} | {a['sim_s'] / 3600:.2f} | {a['wall_s'] / 60:.1f} | {rt:.1f} | {a['samples']} | {a['lane_change']} | {pct:.2f} | {reasons} |"
    if rows:
        lines.append(line("all", total))
        for k, v in agg(["overtake"]).items():
            lines.append(line(f"overtake {k[0]}", v))
        for k, v in agg(["route_kind"]).items():
            lines.append(line(f"route {k[0]}", v))
        for k, v in agg(["strip", "route_kind", "overtake"]).items():
            lines.append(line(" / ".join(map(str, k)), v))
    (out / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print("\n".join(lines))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("--maps", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--strips", default=None)
    p.add_argument("--seeds", default="1-3")
    p.add_argument("--auto-share", type=float, default=0.5)
    p.add_argument("--draw-seed", type=int, default=1)
    p.add_argument("--lanes", default="all", choices=["all", "first"])
    p.add_argument("--turns", default="all", choices=["all", "none"])
    p.add_argument("--seconds", type=float, default=900)
    p.add_argument("--extra", action="append", help="<strip name>=<sim_city options> (repeatable)")
    p.add_argument("--skip", default=None, help="turn route names to leave out, comma separated (s42-x-t4n0)")
    p.add_argument("--traffic-per-route", action="store_true", help="seed 1000 x seed + route index for each route")
    p.add_argument("--paired", action="store_true", help="with --auto-share 1: each run with confirm and with auto")
    p.add_argument("--common-args", default=None, help="sim_city options for every run, one string (S54)")
    r = sub.add_parser("run")
    r.add_argument("--plan", required=True)
    r.add_argument("--summary-only", action="store_true", help="save compact development results only")
    r.add_argument("--out", required=True)
    r.add_argument("--jobs", type=int, default=2)
    r.add_argument("--minutes", type=float, default=None)
    r.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    r.add_argument("--gzip-episode", action="store_true", help="gzip each run's episode.jsonl when it ends")
    r.add_argument("--drop-samples", action="store_true", help="delete each run's samples.jsonl when it ends (S54)")
    r.add_argument("--exe", default="apps/sim/build/sim_city.exe")
    r.add_argument("--provider", default=str(DEFAULT_PROVIDER))
    r.add_argument("--game", default=DEFAULT_GAME)
    s = sub.add_parser("summary")
    s.add_argument("--out", required=True)
    s.add_argument("--plan", default=None)
    args = ap.parse_args()
    if args.cmd == "plan":
        runs = plan(args)
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps({"maps": args.maps, "seeds": args.seeds, "auto_share": args.auto_share, "runs": runs}, indent=1),
                                  encoding="utf-8", newline="\n")
        kinds = collections.Counter((r["strip"], r["route_kind"], r["overtake"]) for r in runs)
        for k, v in sorted(kinds.items()):
            print(f"{v:4d}  {' / '.join(k)}")
        print(f"{len(runs)} runs")
        return 0
    if args.cmd == "run":
        return run(args)
    return summary(args)


if __name__ == "__main__":
    sys.exit(main())
