"""Narrow turn scenes with oncoming traffic (S51, docs/43 bundle 43-1s, README "좁은 회전과 맞은편 차").

  turn_scenes.py strips  [--maps apps/sim/out/maps-s51] [--provider <dll>] [--game <folder>] [--sdmap-cache <bin>]
  turn_scenes.py plan    --out <dir> [--backs 20,50,80,110] [--speed 30] [--near 40] [--seeds same,3]
  turn_scenes.py run     --set before|after|line --exe <sim_city.exe> --out <batch dir> [--plans <dir>] [--jobs 2]
                         [--only narrow,research,same] [--provider <dll>] [--sim-args "<more sim_city arguments>"]
  turn_scenes.py summary --out <batch dir> [--plans <dir>]
  turn_scenes.py compare --before <batch dir> --after <batch dir> [--plans <dir>]
  turn_scenes.py identity --a <batch dir> --b <batch dir> [--only ...]   (S54: run by run, wall time left out)
  turn_scenes.py table   --col <label>=<batch dir> [--col ...]           (S54: the summaries side by side)
  turn_scenes.py both    --exe <sim_city.exe with the C9 headers> --out <dir> [--only ...] [--match ...]
                         (before and after at once, one process each, then summary and compare: the rerun)

strips: the 3 m road turns of research/junction_turn (out/cases.csv) chosen here (RESEARCH), each on a route
planned by the provider (--plan-route) from up to 300 m before the case's start to up to 250 m past its goal
(the first pair whose route takes the turn by the case's nodes; a long one cut APPROACH_M before the turn),
made into a strip by city_strips.py make (C1 graph, junction dump), and DERIVED: a strip along another's
planned route leaving the case's prefab by another node. The provider is only run, never changed; the SD map
cache is a copy (--sdmap-cache), so the provider folder is left as it is. The scenes (SCENES) take each case's
turn as a turn-off of a strip that goes through the junction another way: C1 has the exit road's lane toward
the junction only as such a strip's incoming branch.

plan: three plan files in --out (city_batch.py's format, args lists):
  plan-narrow.json   the six narrow turns of S47 (README "L3에 넘기는 것": all on no_vehicles roads) with
                     plan-same.json's arguments, plus one AI vehicle injected into the oncoming lane of the
                     turn's exit road (sim_city --inject) when the truck's front comes within --near m of
                     where that lane enters the junction: --backs m before it, at --speed km/h, for each
                     seed (same: plan-same's own; then the others)
  plan-research.json the strips' turns the same way, and once without an injection
  plan-same.json     plan-same.json of S47 (114 runs) as it is
Every run gets --junction-paths; run --set after adds --turn-conflicts (C9), --set line also --turn-predictor
line (S54: junction_turn::Inputs::predictor). --sim-args go after them (S54: the AI rules, e.g. "--ai-ego-timing
s47 --ai-stop-short 0" for the simulator before S54). Run names stay the same in all sets, so compare pairs them.
Each run's samples.jsonl is deleted when it ends (city_batch.py --drop-samples).

run: city_batch.py run for each plan into <batch dir>/<narrow|research|same> (below normal priority,
episode.jsonl gzipped). summary: per run and per scene group from metrics.json (the turn of the scene:
its prefab's record in "turns"), into <batch dir>/turns-summary.json and .md. compare: the two side by side.
identity (S54): two batches run by run: metrics.json, decisions.jsonl and episode.jsonl(.gz) equal except the
wall-time measures (WALL_KEYS, keys ending _ms) and what only one side writes (S54's metrics, its "deadlock
ended" events). table (S54): the summaries' measures (TABLE_KEYS) per plan, one column per batch, as S52's table.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import math
import os
import shutil
import statistics
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import city_strips  # noqa: E402

DEFAULT_GAME = os.environ.get("ETS2_DIR", r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2")
PROVIDER = "apps/sim/out/provider-f5cd50b/map_lane_provider.dll"
DOTNET = ROOT / "research/tools/dotnet10/dotnet.exe"
SAME = ROOT / "apps/sim/out/batch-s47/plan-same.json"
PLANS = ROOT / "apps/sim/out/batch-s51"
NARROW = ["drive2-exit-t27n0-l0-confirm-s1", "drive2-exit-t30n0-l0-confirm-s1", "drive4-rb-t8n0-l0-confirm-s1",
          "drive4-road2-t1n0-l0-confirm-s1", "drive4-road3-t34n0-l0-confirm-s2", "drive5-city-t24n0-l0-confirm-s2"]
# 3 m road turns of research/junction_turn (docs/36). Every 3 m road of these cases (and every 3 m lane of the
# S42-S51 strips, 149) is no_vehicles in C1: the game's AI drives none of them. Montpellier's
# narrow_x_r1_minim_t turns leave the 3 m road onto a local 4.5 m road the AI drives (02R: R 3.5 m, the
# tightest of all; 01L); Hannover's minim T (10R) has 3 m roads on both sides (the injected vehicle only).
# Strips planned through the cases (strips): name -> case.
RESEARCH = {"s51-mon-02R": "fr_montpellier_fr_r1_narrow_x_r1_minim_t_02R",
            "s51-mon-01L": "fr_montpellier_fr_r1_narrow_x_r1_minim_t_01L",
            "s51-han-10R": "de_hannover_ger_r1_minim_x_r1_t_minim_10R"}
# A strip along another one's planned route that leaves the case's prefab by another node: name -> (strip,
# node index). Hannover's 10R enters by node 1; this one goes on by node 2.
DERIVED = {"s51-han-12S": ("s51-han-10R", 2)}
# The scenes: each case's turn as a turn-off of a strip that goes through its junction another way, so that
# the C1 graph has the exit road's lane toward the junction (an incoming branch; C1 leaves out the other
# direction of the strip's own roads, provider README "경로 띠" limits): name -> (strip, case, exit node index).
SCENES = {"s51-mon-01L-turn": ("s51-mon-02R", "fr_montpellier_fr_r1_narrow_x_r1_minim_t_01L", 1),
          "s51-mon-02R-turn": ("s51-mon-01L", "fr_montpellier_fr_r1_narrow_x_r1_minim_t_02R", 2),
          "s51-han-10R-turn": ("s51-han-12S", "de_hannover_ger_r1_minim_x_r1_t_minim_10R", 0)}
APPROACH_M = 450   # a long planned route is cut to start this far before the turn's prefab
SEEDS_RESEARCH = [1, 2]


def _opt(args: list[str], key: str) -> str | None:
    return args[args.index(key) + 1] if key in args else None


def _load(path) -> dict:
    return json.loads(Path(ROOT / path).read_text(encoding="utf-8"))


def oncoming_lane(graph: dict, prefab: str, exit_item: str | None) -> dict | None:
    """The lane coming into the junction on the truck's exit road: a road lane of exit_item (None: the road
    the turn-off leaves by, a branch lane after the prefab that is not a route item) whose next is a curve
    of the prefab. Its end is where it enters the junction."""
    lanes = {l["id"]: l for l in graph["lanes"]}
    if exit_item is None:
        exits = [l for l in graph["lanes"] if l["kind"] == "road" and not l.get("route_item")
                 and any(lanes[q]["item"] == prefab for q in l["prev"])]
        if not exits:
            return None
        exit_item = exits[0]["item"]
    into = [l for l in graph["lanes"] if l["kind"] == "road" and l["item"] == exit_item
            and any(lanes[q]["item"] == prefab and lanes[q]["kind"] == "junction" for q in l["next"])]
    if not into:
        return None
    lane = min(into, key=lambda l: l.get("rank", 0))
    end = lane["points"][-1]
    return {"lane": lane["id"], "x": end[0], "y": end[1], "class": lane["class"], "width_m": lane["width_m"], "exit_item": exit_item}


def injection(o: dict, back: float, speed: float, near: float) -> str:
    return f"lane={o['lane']};back={back:g};near={o['x']:.2f},{o['y']:.2f},{near:g};speed={speed:g};name=oncoming-b{back:g}"


def _seed_args(args: list[str], seed: int) -> list[str]:
    out = list(args)
    out[out.index("--seed") + 1] = str(seed)
    return out


def strips(a) -> int:
    maps = Path(a.maps)
    src = maps / "src"
    src.mkdir(parents=True, exist_ok=True)
    cache = a.sdmap_cache
    cases = {r["case"]: r for r in csv.DictReader(open(ROOT / "research/junction_turn/out/cases.csv", encoding="utf-8"))}
    for name, case in RESEARCH.items():
        if (maps / f"{name}.strip.json").exists():
            print(f"{name}: strip there")
            continue
        research = json.loads((ROOT / f"research/junction_turn/lanes/tmp/{case}.route.json").read_text(encoding="utf-8"))
        prefab = cases[case]["prefab"].lstrip("0")
        item = next(it for it in research["items"] if it["kind"] == "prefab" and it["uid"].lstrip("0") == prefab)
        poly = research["polyline"]
        h0 = math.atan2(poly[3][1] - poly[0][1], poly[3][0] - poly[0][0])
        h1 = math.atan2(poly[-1][1] - poly[-4][1], poly[-1][0] - poly[-4][0])
        goal = research.get("goal") or poly[-1][:2]
        planned = None
        # The goal 250 m past the case's goal, else the case's own; the start up to 300 m before the case's.
        for back, ahead in ((300, 250), (220, 250), (150, 250), (300, 0), (150, 0), (60, 0), (0, 0)):
            fx, fy = poly[0][0] - back * math.cos(h0), poly[0][1] - back * math.sin(h0)
            gx, gy = goal[0] + ahead * math.cos(h1), goal[1] + ahead * math.sin(h1)
            out = src / f"{name}.json"
            cmd = [str(DOTNET), str(ROOT / a.provider), "--game", a.game, "--plan-route", "--from", f"{fx:.2f},{fy:.2f},{math.degrees(h0):.1f}",
                   "--to", f"{gx:.2f},{gy:.2f}", "--sdmap-cache", cache, "--out", str(out)]
            r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
            route_file = src / f"{name}.route.json"
            if r.returncode != 0 or not route_file.exists():
                print(f"{name}: no route from {back} m back, {ahead} m on ({r.stderr.strip()[-80:]})")
                continue
            route = json.loads(route_file.read_text(encoding="utf-8"))
            hit = [it for it in route["items"] if it["kind"] == "prefab" and it["uid"].lstrip("0") == prefab]
            if hit and hit[0]["entry_node"] == item["entry_node"] and hit[0]["exit_node"] == item["exit_node"]:
                planned = route_file
                print(f"{name}: route {route['length_m']:.0f} m from {back} m before the case's start to {ahead} m past its goal")
                break
            print(f"{name}: the route from {back} m back, {ahead} m on does not take the turn")
        if planned is None:
            print(f"{name}: no route through the turn; skipped")
            continue
        route = json.loads(planned.read_text(encoding="utf-8"))
        at = next(it["s_start_m"] for it in route["items"] if it["kind"] == "prefab" and it["uid"].lstrip("0") == prefab)
        first = max([k for k, it in enumerate(route["items"]) if it["s_start_m"] <= at - APPROACH_M] or [0])
        ns = argparse.Namespace(route=str(planned), name=name, maps=str(maps), provider=str(ROOT / a.provider), game=a.game,
                                dotnet=str(DOTNET), sdmap_cache=cache, force=False, from_item=first, to_item=None)
        city_strips.make(ns)
    for name, (src_name, node_index) in DERIVED.items():
        if (maps / f"{name}.strip.json").exists() or not (maps / f"{src_name}.strip.json").exists():
            continue
        src = json.loads((maps / f"{src_name}.strip.json").read_text(encoding="utf-8"))
        planned = json.loads(Path(ROOT / src["source_route"]).read_text(encoding="utf-8"))
        prefab = cases[RESEARCH[src_name]]["prefab"].lstrip("0")
        uids = [it["uid"].lstrip("0") for it in planned["items"]]
        k = uids.index(prefab)
        first = max([j for j, it in enumerate(planned["items"]) if it["s_start_m"] <= planned["items"][k]["s_start_m"] - APPROACH_M] or [0])
        route = city_strips.cut_route(planned, first, k + 1)
        node = _node(_load(src["junctions"]), prefab, node_index)
        route["items"][-1].update(exit_node=node["uid"], exit_curves=[])
        route.pop("goal", None)
        f = maps / "src" / f"{name}.route.json"
        f.write_text(json.dumps(route, separators=(",", ":")), encoding="utf-8", newline="\n")
        ns = argparse.Namespace(route=str(f), name=name, maps=str(maps), provider=str(ROOT / a.provider), game=a.game,
                                dotnet=str(DOTNET), sdmap_cache=cache, force=False, from_item=0, to_item=None)
        city_strips.make(ns)
    return 0


def _node(dump: dict, prefab: str, index: int) -> dict:
    p = next(p for p in dump["prefabs"] if p["uid"].lstrip("0") == prefab)
    return next(n for n in p["nodes"] if n["node"] == index)


def turn_off_route(maps: Path, strip_name: str, prefab: str, node_index: int, turn_deg: float) -> tuple[Path, str]:
    """The strip's route up to the prefab, leaving it by that node (city_strips.turn_offs' file, written here
    also when turn_offs left it out for a player-only wall on its branch), and the exit road's item."""
    strip = json.loads((maps / f"{strip_name}.strip.json").read_text(encoding="utf-8"))
    route = _load(strip["route"])
    dump = _load(strip["junctions"])
    graph = _load(strip["graph"])
    k = [it["uid"].lstrip("0") for it in route["items"]].index(prefab)
    node = _node(dump, prefab, node_index)
    f = maps / f"{strip_name}-t{k}n{node_index}.route.json"
    if not f.exists():
        items = [dict(x) for x in route["items"][:k]] + [dict(route["items"][k], exit_node=node["uid"], exit_curves=[], turn_deg=turn_deg)]
        r = {key: v for key, v in route.items() if key not in ("items", "polyline", "goal")}
        r.update(items=items, polyline=[], note=f"S51: the strip's path, leaving it at prefab {prefab} by node {node_index}")
        f.write_text(json.dumps(r, separators=(",", ":")), encoding="utf-8", newline="\n")
    curves = [l for l in graph["lanes"] if l["item"] == prefab and l["kind"] == "junction" and l["rank"] in node.get("output_curves", [])]
    lanes = {l["id"]: l for l in graph["lanes"]}
    exits = [lanes[q]["item"] for c in curves for q in c["next"] if lanes[q]["item"] != prefab]
    return f, (exits[0] if exits else None)


def _research_runs(maps: Path, backs, speed, near, seeds) -> list[dict]:
    runs = []
    cases = {r["case"]: r for r in csv.DictReader(open(ROOT / "research/junction_turn/out/cases.csv", encoding="utf-8"))}
    for name, (strip_name, case, node_index) in SCENES.items():
        f = maps / f"{strip_name}.strip.json"
        if not f.exists():
            continue
        strip = json.loads(f.read_text(encoding="utf-8"))
        graph = _load(strip["graph"])
        prefab = cases[case]["prefab"].lstrip("0")
        route_file, exit_item = turn_off_route(maps, strip_name, prefab, node_index, float(cases[case]["turn_deg"]))
        o = oncoming_lane(graph, prefab, exit_item) if exit_item else None
        route = route_file.resolve().relative_to(ROOT).as_posix()
        base = ["--graph", strip["graph"], "--map-name", strip_name, "--junctions", strip["junctions"], "--route", route,
                "--seconds", "300", "--no-goal", "--max-standing-s", "120"]
        if strip.get("lane_starts"):
            base += ["--start", ",".join(f"{v:g}" for v in strip["lane_starts"][0])]
        for seed in seeds:
            meta = {"group": name, "turn_prefab": prefab, "case": case, "seed": seed}
            runs.append({"name": f"{name}-none-s{seed}", "args": base + ["--seed", str(seed)], **meta, "back": None})
            if o is None:
                continue
            for back in backs:
                runs.append({"name": f"{name}-b{back:g}-s{seed}", "args": base + ["--seed", str(seed), "--inject", injection(o, back, speed, near)],
                             **meta, "back": back, "oncoming": o})
    return runs


def plan(a) -> int:
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    backs = [float(x) for x in a.backs.split(",")]
    same = json.loads(SAME.read_text(encoding="utf-8"))
    by_name = {r["name"]: r for r in same["runs"]}
    runs = []
    for name in NARROW:
        r = by_name[name]
        graph = _load(_opt(r["args"], "--graph"))
        route = _load(_opt(r["args"], "--route"))
        prefab = route["items"][-1]["uid"].lstrip("0")
        o = oncoming_lane(graph, prefab, None)
        own_seed = int(_opt(r["args"], "--seed"))
        seeds = [own_seed] + [int(s) for s in a.seeds.split(",") if s != "same" and int(s) != own_seed]
        for seed in seeds:
            for back in backs:
                runs.append({"name": f"{name}-b{back:g}-s{seed}", "args": _seed_args(r["args"], seed) + ["--inject", injection(o, back, a.speed, a.near)],
                             "group": name, "turn_prefab": prefab, "seed": seed, "back": back, "oncoming": o})
    note = (f"S51 43-1s: the six narrow turns of S47 with an AI vehicle injected into the oncoming lane of the exit road "
            f"(--near {a.near:g} m, --speed {a.speed:g} km/h, backs {a.backs}); provider {PROVIDER}")
    (out / "plan-narrow.json").write_text(json.dumps({"note": note, "provider": PROVIDER, "runs": runs}, indent=1), encoding="utf-8", newline="\n")
    rruns = _research_runs(ROOT / a.maps, backs, a.speed, a.near, SEEDS_RESEARCH)
    (out / "plan-research.json").write_text(json.dumps({"note": "S51 43-1s: 3 m road turns of research/junction_turn as turn-offs of strips in apps/sim/out/maps-s51",
                                                        "provider": PROVIDER, "runs": rruns}, indent=1), encoding="utf-8", newline="\n")
    sruns = [dict(r, group=r["name"].rsplit("-s", 1)[0]) for r in same["runs"]]
    (out / "plan-same.json").write_text(json.dumps({"note": "S47 plan-same.json (114 runs) as it is", "provider": PROVIDER, "runs": sruns}, indent=1),
                                        encoding="utf-8", newline="\n")
    print(f"{len(runs)} narrow, {len(rruns)} research, {len(sruns)} same runs in {out}")
    return 0


def run(a) -> int:
    plans = Path(a.plans)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    extra = ["--junction-paths"] + (["--turn-conflicts"] if a.set in ("after", "line") else []) + (["--turn-predictor", "line"] if a.set == "line" else [])
    extra += a.sim_args.split()
    for kind in a.only.split(","):
        src = json.loads((plans / f"plan-{kind}.json").read_text(encoding="utf-8"))
        runs = [dict(r, args=r["args"] + extra) for r in src["runs"] if re.search(a.match, r["name"])]
        if not runs:
            continue
        p = out / f"plan-{kind}.json"
        p.write_text(json.dumps(dict(src, set=a.set, runs=runs), indent=1), encoding="utf-8", newline="\n")
        cmd = [sys.executable, str(ROOT / "apps/sim/python/city_batch.py"), "run", "--plan", str(p), "--out", str(out / kind), "--jobs", str(a.jobs),
               "--gzip-episode", "--drop-samples", "--exe", str(Path(a.exe).resolve()), "--provider", a.provider, "--game", a.game]
        print(" ".join(cmd), flush=True)
        r = subprocess.run(cmd, cwd=ROOT)
        if r.returncode:
            return r.returncode
    return 0


def _turn(m: dict, prefab: str | None) -> dict | None:
    if not prefab:
        return None
    rec = [t for t in m.get("turns", []) if t["prefab"].lstrip("0") == prefab]
    return max(rec, key=lambda t: t["encroach"]["out_m"]) if rec else None


def _runs(batch: Path, plans: Path) -> list[dict]:
    rows = []
    for kind in ("narrow", "research", "same"):
        p = batch / f"plan-{kind}.json"
        if not p.exists():
            p = plans / f"plan-{kind}.json"
        if not p.exists():
            continue
        for r in json.loads(p.read_text(encoding="utf-8"))["runs"]:
            f = batch / kind / r["name"] / "metrics.json"
            if not f.exists():
                continue
            m = json.loads(f.read_text(encoding="utf-8"))
            prefab = r.get("turn_prefab")
            if kind == "same" and not prefab:
                route = _opt(r["args"], "--route")
                if route and "-t" in Path(route).name:
                    prefab = _load(route)["items"][-1]["uid"].lstrip("0")
            t = _turn(m, prefab)
            inj = m.get("injections") or []
            dl = m.get("deadlocks", {})
            dl_ends: dict[str, int] = {}
            for x in dl.get("list", []):
                dl_ends[x.get("end") or "never"] = dl_ends.get(x.get("end") or "never", 0) + 1
            pc = m.get("prediction_cost") or {}
            rows.append({"kind": kind, "name": r["name"], "group": r.get("group", r["name"]), "back": r.get("back"), "seed": r.get("seed"),
                         "end": m["end_reason"], "collision": m.get("collision"), "rtf": m["realtime_factor"], "sim_s": m["sim_s"],
                         "error_max_m": m["lateral"]["error_max_m"], "tractor_out_max_m": m["lateral"]["tractor_out_max_m"],
                         "ai_for_ego": {k: m["ai_for_ego"][k] for k in ("events", "stops", "max_decel_mps2", "over_2")} if "ai_for_ego" in m else None,
                         "deadlocks": dl.get("count"), "deadlocks_resolved": dl.get("resolved"), "deadlocks_never": dl.get("never_resolved"),
                         "deadlock_ends": dl_ends, "ai_releases": m.get("ai", {}).get("ego_releases"), "ai_short_stops": m.get("ai", {}).get("short_stops"),
                         "ai_forced": m.get("ai", {}).get("forced_goes"), "every_span": pc.get("every_span"), "inside_s": pc.get("inside_s"),
                         "deadlock_ai": sorted({x["ai"] for x in m.get("deadlocks", {}).get("list", [])}), "prediction": m.get("prediction_cost"),
                         "cost_prediction_ms": m.get("cost_ms", {}).get("prediction"),
                         "injected": [(i.get("t"), i.get("error")) for i in inj], "turn": t})
    return rows


def _stats(values: list[float]) -> dict:
    v = [x for x in values if x is not None]
    if not v:
        return {"n": 0}
    return {"n": len(v), "median": round(statistics.median(v), 2), "max": round(max(v), 2)}


def _sum_counts(counts: list[dict]) -> dict:
    out: dict[str, int] = {}
    for c in counts:
        for k, n in c.items():
            out[k] = out.get(k, 0) + n
    return out


def summarize(rows: list[dict]) -> dict:
    out = {}
    for kind in ("narrow", "research", "same"):
        rs = [r for r in rows if r["kind"] == kind]
        if not rs:
            continue
        ends: dict[str, int] = {}
        for r in rs:
            ends[r["end"]] = ends.get(r["end"], 0) + 1
        turns = [r["turn"] for r in rs if r["turn"]]
        tight = [t for t in turns if t["radius_m"] is not None and t["radius_m"] < 6]
        enc = [t["encroach"] for t in turns]
        afe = [t["ai_for_ego"] for t in turns]
        out[kind] = {
            "runs": len(rs), "ends": ends, "collisions": sum(1 for r in rs if r["end"] == "collision"),
            "rtf": _stats([r["rtf"] for r in rs]),
            "turn_found": len(turns),
            "tracking_error_tight_max_m": _stats([t["encroach"]["error_max_m"] for t in tight]),
            "tracking_error_tight_over_0_4": sum(1 for t in tight if t["encroach"]["error_max_m"] > .4),
            "out_m": _stats([e["out_m"] for e in enc]), "others_m": _stats([e["others_m"] for e in enc]), "oncoming_m": _stats([e["oncoming_m"] for e in enc]),
            "out_over_planned_over_0_4": sum(1 for e in enc if e.get("out_over_planned_m") is not None and e["out_over_planned_m"] > .4),
            "planned_known": sum(1 for e in enc if e.get("planned_out_m") is not None),
            "inside_margin_runs": sum(1 for e in enc if e["inside_margin"] > 0),
            "min_distance_m": _stats([e["min_distance_m"] for e in enc]),
            "time_gap_s": _stats([e["time_gap_s"] for e in enc]),
            "ai_for_ego_turn_events": sum(x["events"] for x in afe), "ai_for_ego_turn_over_2": sum(x["over_2"] for x in afe),
            "ai_for_ego_run_over_2": sum((r["ai_for_ego"] or {}).get("over_2", 0) for r in rs),
            "deadlocks": sum(r["deadlocks"] or 0 for r in rs),
            # a deadlock event per (re)start; the same vehicle again later in the run is one pair
            "deadlock_runs": sum(1 for r in rs if r["deadlocks"]), "deadlock_pairs": sum(len(r["deadlock_ai"]) for r in rs),
            # Deadlocks resolved (how) and never resolved; the AI's releases, stops short of the truck's path, forced
            # goes (the simulator's deadlock guard); every span's C9 time per update and the time inside someone's space.
            "deadlocks_never": sum(r.get("deadlocks_never") or 0 for r in rs),
            "deadlock_ends": _sum_counts([r.get("deadlock_ends") or {} for r in rs]),
            "deadlock_runs_never": sum(1 for r in rs if r.get("deadlocks_never")),
            "ai_releases": sum(r.get("ai_releases") or 0 for r in rs), "ai_short_stops": sum(r.get("ai_short_stops") or 0 for r in rs),
            "ai_forced": sum(r.get("ai_forced") or 0 for r in rs),
            "span_cost_p99_ms": _stats([(r.get("every_span") or {}).get("p99_ms") for r in rs if (r.get("every_span") or {}).get("updates")]),
            "span_cost_max_ms": _stats([(r.get("every_span") or {}).get("max_ms") for r in rs if (r.get("every_span") or {}).get("updates")]),
            "inside_s": _stats([r.get("inside_s") for r in rs if r.get("inside_s") is not None]),
            "wait_s_per_turn": _stats([t["wait_s"] for t in turns]),
            "conflict_wait_s_per_turn": _stats([t.get("conflict_wait_s") for t in turns]),
            "others_over_planned_over_0_4": sum(1 for e in enc if e.get("others_over_planned_m") is not None and e["others_over_planned_m"] > .4),
            "c9_plans": {p: sum(1 for t in turns if any(x[1] == p for x in (t.get("c9") or {}).get("plans", []))) for p in ("slow", "wait", "creep", "blocked")},
            "prediction_p99_ms": _stats([(r["prediction"] or {}).get("p99_ms") for r in rs if (r["prediction"] or {}).get("calls")]),
            "not_injected": sum(1 for r in rs for t, e in r["injected"] if t is None),
        }
    return out


def summary(a) -> int:
    batch = Path(a.out)
    rows = _runs(batch, Path(a.plans))
    s = summarize(rows)
    (batch / "turns-summary.json").write_text(json.dumps({"summary": s, "runs": rows}, indent=1), encoding="utf-8", newline="\n")
    lines = [f"# {batch}", ""]
    for kind, v in s.items():
        lines.append(f"## {kind}")
        lines += [f"- {k}: {json.dumps(x)}" for k, x in v.items()]
        lines.append("")
    lines.append("| run | end | rtf | radius | err | out | others | oncoming | planned | dist | gap | margin | afe ev/>2 | wait | dl |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        t = r["turn"]
        if not t and r["kind"] == "same":
            continue
        e = t["encroach"] if t else {}
        f = lambda v: "" if v is None else (f"{v:.2f}" if isinstance(v, float) else str(v))  # noqa: E731
        lines.append(f"| {r['name']} | {r['end']} | {r['rtf']} | {f(t and t['radius_m'])} | {f(e.get('error_max_m'))} | {f(e.get('out_m'))} | {f(e.get('others_m'))} | "
                     f"{f(e.get('oncoming_m'))} | {f(e.get('planned_out_m'))} | {f(e.get('min_distance_m'))} | {f(e.get('time_gap_s'))} | {f(e.get('inside_margin'))} | "
                     f"{t['ai_for_ego']['events'] if t else ''}/{t['ai_for_ego']['over_2'] if t else ''} | {f(t and t['wait_s'])} | {r['deadlocks']} |")
    (batch / "turns-summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print("\n".join(lines[: 4 + sum(len(v) + 2 for v in s.values())]))
    return 0


def compare(a) -> int:
    b = {r["name"]: r for r in _runs(Path(a.before), Path(a.plans))}
    f = {r["name"]: r for r in _runs(Path(a.after), Path(a.plans))}
    both = sorted(set(b) & set(f))
    worse = []
    for n in both:
        x, y = b[n], f[n]
        if (x["end"] == "arrived" and y["end"] != "arrived") or (x["end"] != "collision" and y["end"] == "collision") \
                or (x["end"] not in ("stuck", "standing") and y["end"] in ("stuck", "standing")):
            worse.append((n, x["end"], y["end"]))
    print(f"{len(both)} runs in both; worse ends after: {len(worse)}")
    for w in worse:
        print("  ", *w)
    sb, sf = summarize(list(b.values())), summarize(list(f.values()))
    for kind in sb:
        print(f"## {kind}")
        for k in sb[kind]:
            print(f"  {k}: {json.dumps(sb[kind][k])}  ->  {json.dumps(sf.get(kind, {}).get(k))}")
    # Per scene group (narrow, research): before -> after.
    print("## groups (before -> after): runs, collisions, ends, err max, out max, others max, min distance median, "
          "AI decel > 2 (turn), conflict wait median/max, deadlocks")
    for kind in ("narrow", "research"):
        groups = sorted({r["group"] for r in b.values() if r["kind"] == kind})
        for g in groups:
            cells = []
            for side in (b, f):
                rs = [r for r in side.values() if r["kind"] == kind and r["group"] == g]
                ts = [r["turn"] for r in rs if r["turn"]]
                ends: dict[str, int] = {}
                for r in rs:
                    ends[r["end"]] = ends.get(r["end"], 0) + 1
                mx = lambda k: max([t["encroach"][k] for t in ts if t["encroach"].get(k) is not None] or [float("nan")])  # noqa: E731
                d = _stats([t["encroach"]["min_distance_m"] for t in ts])
                w = _stats([t.get("conflict_wait_s") for t in ts])
                cells.append(f"{len(rs)} {sum(r['end'] == 'collision' for r in rs)} {ends} {mx('error_max_m'):.2f} {mx('out_m'):.2f} {mx('others_m'):.2f} "
                             f"{d.get('median')} {sum(t['ai_for_ego']['over_2'] for t in ts)} {w.get('median')}/{w.get('max')} {sum(r['deadlocks'] or 0 for r in rs)}")
            print(f"  {kind} {g}: {cells[0]}  ->  {cells[1]}")
    return 0


# Measures of wall time (they differ run to run) and of the provider's start; keys ending _ms too.
WALL_KEYS = {"wall_s", "realtime_factor", "cost_ms", "prediction_cost", "provider_start_ms", "planner_lane_loads", "wall"}


def _strip_wall(x):
    if isinstance(x, dict):
        return {k: _strip_wall(v) for k, v in x.items() if k not in WALL_KEYS and not k.endswith("_ms")}
    if isinstance(x, list):
        return [_strip_wall(v) for v in x]
    return x


def _common(a, b, path=""):
    """The first difference of a and b over the keys both have ('' none)."""
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) & set(b)):
            d = _common(a[k], b[k], f"{path}.{k}")
            if d:
                return d
        return ""
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return f"{path}: {len(a)} vs {len(b)} items"
        for i, (x, y) in enumerate(zip(a, b)):
            d = _common(x, y, f"{path}[{i}]")
            if d:
                return d
        return ""
    return "" if a == b else f"{path}: {json.dumps(a)[:80]} vs {json.dumps(b)[:80]}"


def _lines(d: Path, name: str, skip_events=()):
    import gzip
    f = d / name
    if not f.exists() and (d / (name + ".gz")).exists():
        with gzip.open(d / (name + ".gz"), "rt", encoding="utf-8") as fh:
            text = fh.read()
    elif f.exists():
        text = f.read_text(encoding="utf-8")
    else:
        return None
    out = []
    for line in text.splitlines():
        if not line.strip():
            continue
        x = json.loads(line)
        if isinstance(x, dict) and x.get("event") in skip_events:
            continue
        out.append(_strip_wall(x))
    return out


def identity(a) -> int:
    """Two batches run by run: equal except wall time and what only one side writes."""
    A, B = Path(a.a), Path(a.b)
    same = differ = 0
    for kind in a.only.split(","):
        if not (A / kind).exists() or not (B / kind).exists():
            continue
        names = sorted(p.parent.name for p in (A / kind).glob("*/metrics.json") if (B / kind / p.parent.name / "metrics.json").exists())
        for n in names:
            da, db = A / kind / n, B / kind / n
            ma = _strip_wall(json.loads((da / "metrics.json").read_text(encoding="utf-8")))
            mb = _strip_wall(json.loads((db / "metrics.json").read_text(encoding="utf-8")))
            d = _common(ma, mb, "metrics")
            if not d:
                for f in ("decisions.jsonl", "episode.jsonl"):
                    la, lb = _lines(da, f, ("deadlock ended",)), _lines(db, f, ("deadlock ended",))
                    if la is None or lb is None:
                        continue
                    d = _common(la, lb, f)
                    if d:
                        break
            if d:
                differ += 1
                print(f"differ {kind}/{n}: {d}")
            else:
                same += 1
    print(f"identical {same}, different {differ}")
    return 1 if differ else 0


TABLE_KEYS = ["runs", "ends", "collisions", "rtf", "deadlocks", "deadlock_runs", "deadlocks_never", "deadlock_runs_never", "deadlock_ends",
              "ai_releases", "ai_short_stops", "ai_forced", "wait_s_per_turn", "conflict_wait_s_per_turn", "ai_for_ego_turn_over_2",
              "ai_for_ego_run_over_2", "out_over_planned_over_0_4", "others_over_planned_over_0_4", "inside_margin_runs", "min_distance_m",
              "c9_plans", "prediction_p99_ms", "span_cost_p99_ms", "span_cost_max_ms", "inside_s", "tracking_error_tight_over_0_4"]


def table(a) -> int:
    """The summaries side by side (S52's table: one column per batch, one table per plan)."""
    cols = []
    for c in a.col:
        label, d = c.split("=", 1)
        f = Path(d) / "turns-summary.json"
        cols.append((label, json.loads(f.read_text(encoding="utf-8"))["summary"] if f.exists() else {}))

    def fmt(v):
        if isinstance(v, dict):
            if "median" in v:
                return f"med {v['median']} / max {v['max']} (n {v['n']})"
            if v.get("n") == 0:
                return "-"
            return ", ".join(f"{k} {n}" for k, n in sorted(v.items(), key=lambda kv: -kv[1] if isinstance(kv[1], (int, float)) else 0))
        return "-" if v is None else str(v)
    for plan_name in ("narrow", "research", "same"):
        if not any(plan_name in s for _, s in cols):
            continue
        print(f"\n### {plan_name}\n")
        print("| | " + " | ".join(c for c, _ in cols) + " |")
        print("|---|" + "---|" * len(cols))
        for k in TABLE_KEYS:
            print(f"| {k} | " + " | ".join(fmt(s.get(plan_name, {}).get(k)) for _, s in cols) + " |")
    return 0


def both(a) -> int:
    """Before (--junction-paths) and after (--junction-paths --turn-conflicts) with one build, at once (one
    process each: the same load), then each summary and the comparison (<out>/compare.txt)."""
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    procs = []
    for s in ("before", "after"):
        cmd = [sys.executable, str(Path(__file__).resolve()), "run", "--set", s, "--exe", a.exe, "--out", str(out / s), "--plans", a.plans,
               "--jobs", "1", "--only", a.only, "--match", a.match, "--provider", a.provider, "--game", a.game, "--sim-args", ""]
        procs.append(subprocess.Popen(cmd, cwd=ROOT, stdout=open(out / f"{s}.log", "w", encoding="utf-8"), stderr=subprocess.STDOUT))
    codes = [p.wait() for p in procs]
    for s in ("before", "after"):
        summary(argparse.Namespace(out=str(out / s), plans=a.plans))
    with open(out / "compare.txt", "w", encoding="utf-8", newline=chr(10)) as f:
        old = sys.stdout
        sys.stdout = f
        try:
            compare(argparse.Namespace(before=str(out / "before"), after=str(out / "after"), plans=a.plans))
        finally:
            sys.stdout = old
    print((out / "compare.txt").read_text(encoding="utf-8"))
    return max(codes)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("strips")
    s.add_argument("--maps", default=str(ROOT / "apps/sim/out/maps-s51"))
    s.add_argument("--provider", default=PROVIDER)
    s.add_argument("--game", default=DEFAULT_GAME)
    s.add_argument("--sdmap-cache", required=True, help="a copy of the provider's sdmap-cache.bin")
    p = sub.add_parser("plan")
    p.add_argument("--out", default=str(PLANS))
    p.add_argument("--maps", default="apps/sim/out/maps-s51")
    p.add_argument("--backs", default="20,50,80,110")
    p.add_argument("--speed", type=float, default=30)
    p.add_argument("--near", type=float, default=40)
    p.add_argument("--seeds", default="same,3")
    r = sub.add_parser("run")
    r.add_argument("--set", required=True, choices=["before", "after", "line"])
    r.add_argument("--exe", required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--plans", default=str(PLANS))
    r.add_argument("--jobs", type=int, default=2)
    r.add_argument("--only", default="narrow,research,same")
    r.add_argument("--match", default="", help="only the runs whose name matches this regular expression")
    r.add_argument("--provider", default=PROVIDER)
    r.add_argument("--game", default=DEFAULT_GAME)
    r.add_argument("--sim-args", default="", help="more sim_city arguments for every run (S54), one string")
    i = sub.add_parser("identity")
    i.add_argument("--a", required=True)
    i.add_argument("--b", required=True)
    i.add_argument("--only", default="narrow,research,same")
    t = sub.add_parser("table")
    t.add_argument("--col", action="append", required=True, help="<label>=<batch dir> (its turns-summary.json)")
    m = sub.add_parser("summary")
    m.add_argument("--out", required=True)
    m.add_argument("--plans", default=str(PLANS))
    c = sub.add_parser("compare")
    c.add_argument("--before", required=True)
    c.add_argument("--after", required=True)
    c.add_argument("--plans", default=str(PLANS))
    b = sub.add_parser("both")
    b.add_argument("--exe", required=True)
    b.add_argument("--out", required=True)
    b.add_argument("--plans", default=str(PLANS))
    b.add_argument("--only", default="narrow,research,same")
    b.add_argument("--match", default="")
    b.add_argument("--provider", default=PROVIDER)
    b.add_argument("--game", default=DEFAULT_GAME)
    a = ap.parse_args()
    return {"strips": strips, "plan": plan, "run": run, "summary": summary, "compare": compare, "both": both,
            "identity": identity, "table": table}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
