"""Strips along route files for sim_city --route (S42, README "경로 띠와 병렬 배치").

A strip is a C1 lane graph exported along a route file (provider --export-lane-graph --route), the
junction dump of its prefabs and the route file itself, which sim_city hands to the provider's
follow (--route): the walker then takes the route's exits and writes route_lane_mismatch events,
and the planner changes lanes for them.

  city_strips.py cut  --route <file> --out <x.route.json> [--from-item a] [--to-item b]
  city_strips.py make --route <file> --name <n> --maps <dir> [--from-item a] [--to-item b]
                      [--provider <dll>] [--game <folder>] [--dotnet <exe>] [--sdmap-cache <bin>]
  city_strips.py objects --maps <dir> --strips a,b [--jobs 2] [--force]
  city_strips.py c1route --graph <C1> --junctions <dump> --name <n> --maps <dir> [--signals <plans>]
  city_strips.py info --strip <maps>/<n>.strip.json

make writes <maps>/<n>.route.json (the cut route), <n>.json (C1), <n>.junctions.json (prefab dump)
and <n>.strip.json (paths, start poses per lane of the first road, lane counts). The provider is
only run, never changed. Items are cut at item boundaries; gaps (ferries) end a cut.

objects writes <maps>/<n>.objects.bin, the triangles of the map's static objects within 40 m of the strip's
lanes (research/map_objects/extract --mesh), and names it in the strip file; city_batch.py gives it to
sim_city --static-world.

c1route is for a strip exported without a route (the walker's default choices): the route file is
the strip's own path, built from the C1 graph and the dump (prefab uid, entry node, exit node: the
nodes whose input / output curves are the spine's curves; the walker reads only these three). It
has no goal, so the provider does not end the lane at it (sim_city's goal ends the episode). With
it a start in another lane of the first road changes lanes to stay on the strip instead of taking
that lane's default exit off the strip.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_GAME = os.environ.get("ETS2_DIR", r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2")
DEFAULT_PROVIDER = ROOT / "bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll"
DEFAULT_DOTNET = ROOT / "research/tools/dotnet10/dotnet.exe"


def _cum(line):
    s = [0.0]
    for a, b in zip(line, line[1:]):
        s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return s


def _at(line, cum, s):
    """Point and heading (rad) of the polyline at arc length s."""
    s = min(max(s, 0.0), cum[-1])
    for i in range(1, len(line)):
        if cum[i] >= s or i == len(line) - 1:
            seg = max(cum[i] - cum[i - 1], 1e-9)
            f = min(max((s - cum[i - 1]) / seg, 0.0), 1.0)
            a, b = line[i - 1], line[i]
            p = [a[k] + f * (b[k] - a[k]) for k in range(len(a))]
            return p, math.atan2(b[1] - a[1], b[0] - a[0])
    return list(line[-1]), 0.0


def cut_route(route: dict, a: int, b: int | None) -> dict:
    """Items [a, b) of a route file (game or sdmap format), its polyline cut at their arc lengths.
    A gap item ends the cut. s_start_m counts from the new first item."""
    items = route["items"]
    b = len(items) if b is None else min(b, len(items))
    sel = []
    for it in items[a:b]:
        if it.get("kind") == "gap" or not it.get("uid"):
            break
        sel.append(dict(it))
    if not sel:
        raise ValueError(f"no items in [{a}, {b})")
    s0 = float(sel[0]["s_start_m"])
    s1 = float(sel[-1]["s_start_m"]) + float(sel[-1]["length_m"])
    line = [list(p) for p in route.get("polyline", [])]
    cum = _cum(line) if len(line) >= 2 else [0.0]
    # The polyline's own length can differ from the items' s (a reconstructed file): scale.
    scale = cum[-1] / max(float(route.get("length_m") or cum[-1]), 1e-9) if len(line) >= 2 else 1.0
    out_line = []
    if len(line) >= 2:
        p0, _ = _at(line, cum, s0 * scale)
        p1, _ = _at(line, cum, s1 * scale)
        out_line = [p0] + [p for p, c in zip(line, cum) if s0 * scale < c < s1 * scale] + [p1]
    for it in sel:
        it["s_start_m"] = round(float(it["s_start_m"]) - s0, 2)
    out = {k: v for k, v in route.items() if k not in ("items", "polyline")}
    out.update({
        "revision": 1,
        "start": [round(out_line[0][0], 2), round(out_line[0][1], 2)] if out_line else route.get("start"),
        "goal": [round(out_line[-1][0], 2), round(out_line[-1][1], 2)] if out_line else route.get("goal"),
        "length_m": round(s1 - s0, 2),
        "items": sel,
        "polyline": out_line,
        "cut": {"from_item": a, "to_item": a + len(sel), "s_from_m": round(s0, 2), "s_to_m": round(s1, 2)},
    })
    for k in ("game_distance_m", "game_time_s", "eta_s"):
        out.pop(k, None)
    return out


def start_heading(route: dict) -> tuple[float, float, float]:
    """Start (x, y) and heading (deg) for --export-lane-graph --from: the polyline's first 15 m."""
    line = route["polyline"]
    cum = _cum(line)
    p0, _ = _at(line, cum, 0.0)
    p1, _ = _at(line, cum, min(15.0, cum[-1]))
    return p0[0], p0[1], math.degrees(math.atan2(p1[1] - p0[1], p1[0] - p0[0]))


def lane_starts(graph: dict, x: float, y: float, along_m: float = 10.0) -> list[list[float]]:
    """Start poses (x, y, heading_deg) on every lane of the strip's first road: the road lane of the
    spine nearest the start, then each of its group (rank order, left first), along_m in."""
    lanes = {l["id"]: l for l in graph["lanes"]}
    best, best_d = None, 1e9
    for l in graph["lanes"]:
        if l["kind"] != "road" or not l.get("route_item"):
            continue
        for p in l["points"][:40]:
            d = math.hypot(p[0] - x, p[1] - y)
            if d < best_d:
                best, best_d = l, d
    if best is None:
        return []
    group = [best]
    for side in ("left", "right"):
        cur = best
        while cur.get(side) and cur[side] in lanes:
            cur = lanes[cur[side]]
            group.append(cur)
    group.sort(key=lambda l: l.get("rank", 0))
    out = []
    for l in group:
        pts = l["points"]
        cum = _cum(pts)
        s = min(along_m, cum[-1] * 0.5)
        p, h = _at(pts, cum, s)
        out.append([round(p[0], 2), round(p[1], 2), round(math.degrees(h), 2)])
    return out


def graph_summary(graph: dict) -> dict:
    lanes = graph["lanes"]
    spine_roads = [l for l in lanes if l["kind"] == "road" and l.get("route_item")]
    by_item: dict[str, dict] = {}
    for l in spine_roads:
        by_item.setdefault(l["item"], l)
    multi = sum(l["length_m"] for l in by_item.values() if l.get("lanes_in_group", 1) > 1)
    total = sum(l["length_m"] for l in by_item.values())
    junction_items = sorted({l["item"] for l in lanes if l["kind"] == "junction"})
    return {
        "lanes": len(lanes),
        "spine_road_m": round(total, 1),
        "multi_lane_road_m": round(multi, 1),
        "max_lanes": max((l.get("lanes_in_group", 1) for l in spine_roads), default=0),
        "off_route_spine_lanes": sum(1 for l in spine_roads if not l.get("on_route", True)),
        "semaphores": sum(len(l.get("semaphores", [])) for l in lanes),
        "junction_items": junction_items,
        "classes": sorted({l.get("class", "") for l in spine_roads}),
    }


def c1_route(graph: dict, dump: dict) -> dict:
    """The strip's own path as a route file: its spine prefabs in order with their entry and exit
    nodes from the dump. Curveless crossings and prefabs missing from the dump are left out."""
    import heapq
    lanes = {l["id"]: l for l in graph["lanes"]}
    prefabs = {p["uid"].lstrip("0"): p for p in dump.get("prefabs", [])}
    sx, sy = graph["route"]["start"]
    # Distance along the spine from the first road's lanes (Dijkstra over route_item lanes).
    first = min((l for l in graph["lanes"] if l["kind"] == "road" and l.get("route_item")),
                key=lambda l: min(math.hypot(p[0] - sx, p[1] - sy) for p in l["points"][:40]))
    group = [first]
    for side in ("left", "right"):
        cur = first
        while cur.get(side) and cur[side] in lanes:
            cur = lanes[cur[side]]
            group.append(cur)
    dist = {l["id"]: 0.0 for l in group}
    heap = [(0.0, l["id"]) for l in group]
    while heap:
        d, i = heapq.heappop(heap)
        if d > dist[i]:
            continue
        for n in lanes[i]["next"]:
            ln = lanes[n]
            if not ln.get("route_item"):
                continue
            nd = d + lanes[i]["length_m"]
            if nd < dist.get(n, 1e18):
                dist[n] = nd
                heapq.heappush(heap, (nd, n))
    items, missing = [], []
    order: dict[str, float] = {}
    for i, d in dist.items():
        l = lanes[i]
        if l["kind"] == "junction" and not l.get("curveless") and l.get("rank", -1) >= 0:
            order[l["item"]] = min(order.get(l["item"], 1e18), d)
    for uid in sorted(order, key=order.get):
        spine = [l for l in graph["lanes"] if l["item"] == uid and l["kind"] == "junction" and l.get("route_item")]
        ins = {l["rank"] for l in spine if any(lanes[p]["item"] != uid for p in l["prev"])}
        outs = {l["rank"] for l in spine if any(lanes[n]["item"] != uid for n in l["next"]) or not l["next"]}
        p = prefabs.get(uid)
        if p is None:
            missing.append(uid)
            continue
        entry = [n for n in p["nodes"] if ins & set(n.get("input_curves", []))]
        exit_ = [n for n in p["nodes"] if outs & set(n.get("output_curves", []))]
        if len(entry) != 1 or len(exit_) != 1:
            missing.append(uid)
            continue
        length = max((l["length_m"] for l in spine), default=0.0)
        items.append({"kind": "prefab", "uid": uid, "entry_node": entry[0]["uid"].lstrip("0"), "exit_node": exit_[0]["uid"].lstrip("0"),
                      "exit_curves": sorted(l["rank"] for l in spine), "lanes_ok": [], "s_start_m": round(order[uid], 1), "length_m": round(length, 1)})
    return {"frame_id": "world", "source": "c1", "revision": 1, "start": [sx, sy], "length_m": graph["route"].get("length_m"),
            "items": items, "c1_missing_prefabs": missing,
            "note": "the strip's own path from its C1 graph (city_strips.py c1route); no goal and no polyline"}


def _heading(points, at_end: bool) -> float:
    a, b = (points[-2], points[-1]) if at_end else (points[0], points[1])
    return math.atan2(b[1] - a[1], b[0] - a[0])


def turn_offs(graph: dict, dump: dict, route: dict, min_branch_m: float = 120.0) -> list[dict]:
    """Routes that leave the strip at one of its prefabs: the spine route up to that prefab, whose exit is
    a side branch's node (a turn the walker would not take by its default rules). The C1 strip has the
    branch for 300 m, so such an episode runs with --no-goal and ends when the truck leaves the branch.
    Branches crossed by a player-only wall or shorter than min_branch_m are skipped."""
    lanes = {l["id"]: l for l in graph["lanes"]}
    prefabs = {p["uid"].lstrip("0"): p for p in dump.get("prefabs", [])}
    out = []
    for k, item in enumerate(route["items"]):
        if item.get("kind") != "prefab" or not item.get("uid"):
            continue
        uid = item["uid"].lstrip("0")
        p = prefabs.get(uid)
        if p is None:
            continue
        mine = [l for l in graph["lanes"] if l["item"] == uid and l["kind"] == "junction"]
        # Curves from the strip's entry node: entered from a spine lane outside the prefab (the curves of
        # a turn lane start there too and are not route items themselves).
        starts = [l for l in mine if any(lanes[q]["item"] != uid and lanes[q].get("route_item") for q in l["prev"])]
        # Curve chains from the spine's entry curves that leave the prefab into a branch lane.
        exits: dict[str, dict] = {}
        stack = [(l, l) for l in starts]
        seen = set()
        while stack:
            first, cur = stack.pop()
            if cur["id"] in seen:
                continue
            seen.add(cur["id"])
            for n in cur["next"]:
                ln = lanes[n]
                if ln["item"] == uid:
                    stack.append((first, ln))
                    continue
                if ln.get("route_item"):
                    continue
                node = [x for x in p["nodes"] if cur["rank"] in x.get("output_curves", [])]
                if len(node) != 1 or node[0]["uid"].lstrip("0") in (item["entry_node"].lstrip("0"), item["exit_node"].lstrip("0")):
                    continue
                # The branch beyond: its length along next (branch lanes only) and walls.
                length, blocked, b = 0.0, False, ln
                for _ in range(50):
                    length += b["length_m"]
                    blocked |= bool(b.get("player_blocked"))
                    nxt = [lanes[q] for q in b["next"] if not lanes[q].get("route_item")]
                    if not nxt or length > 400:
                        break
                    b = nxt[0]
                if blocked or length < min_branch_m:
                    continue
                turn = math.degrees(math.remainder(_heading(cur["points"], True) - _heading(first["points"], False), math.tau))
                key = node[0]["uid"].lstrip("0")
                if key not in exits or abs(turn) < abs(exits[key]["turn_deg"]):
                    exits[key] = {"node": key, "node_index": node[0]["node"], "turn_deg": round(turn, 1), "branch_m": round(length, 1)}
        for e in sorted(exits.values(), key=lambda e: e["node_index"]):
            items = [dict(x) for x in route["items"][:k]] + [dict(item, exit_node=e["node"], exit_curves=[])]
            side = "left" if e["turn_deg"] > 30 else "right" if e["turn_deg"] < -30 else "straight"
            out.append({"prefab": uid, "prefab_index": k, "s_m": item["s_start_m"], "exit_node": e["node"], "node_index": e["node_index"],
                        "turn_deg": e["turn_deg"], "turn": side, "branch_m": e["branch_m"],
                        "route": dict(route, items=items, note=f"the strip's path from its C1 graph, leaving it at prefab {uid} by node {e['node_index']} ({side})")})
    return out


def run(cmd: list[str], out: Path | None = None) -> str:
    print("+", " ".join(cmd), file=sys.stderr)
    r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", cwd=ROOT)
    if r.returncode != 0:
        raise RuntimeError(f"{cmd[2] if len(cmd) > 2 else cmd[0]} failed ({r.returncode}): {r.stderr[-2000:]}")
    if out is not None:
        out.write_text(r.stdout, encoding="utf-8", newline="\n")
    return r.stdout


def curveless_item(items: list[dict], error: str) -> int | None:
    """The item the exporter found no truck curves for. A route can cross one prefab twice."""
    m = re.search(r"prefab ([0-9a-f]+): no curves from node ([0-9a-f]+) to ([0-9a-f]+)", error)
    if not m:
        return None
    crossing = [(it["uid"].lstrip("0"), str(it.get("entry_node", "")).lstrip("0"), str(it.get("exit_node", "")).lstrip("0")) for it in items]
    return crossing.index(m.groups()) if m.groups() in crossing else None


def make(args) -> dict:
    maps = Path(args.maps)
    maps.mkdir(parents=True, exist_ok=True)
    route = json.loads(Path(args.route).read_text(encoding="utf-8"))
    cut = cut_route(route, args.from_item, args.to_item)
    name = args.name
    route_file = maps / f"{name}.route.json"
    route_file.write_text(json.dumps(cut, separators=(",", ":")), encoding="utf-8", newline="\n")
    x, y, h = start_heading(cut)
    graph_file = maps / f"{name}.json"
    base = [str(args.dotnet), str(args.provider), "--game", args.game]
    cache = ["--sdmap-cache", str(args.sdmap_cache)] if args.sdmap_cache else []
    while not graph_file.exists() or args.force:
        try:
            out = run(base + ["--export-lane-graph", "--from", f"{x:.2f},{y:.2f},{h:.2f}", "--route", str(route_file.resolve()),
                              "--out", str(graph_file.resolve())] + cache)
        except RuntimeError as e:
            # A prefab the route crosses without truck curves (the game GPS also takes small-vehicle
            # curves): the strip ends before it.
            k = curveless_item(cut["items"], str(e))
            if not k:
                raise
            print(f"prefab {cut['items'][k]['uid']} (item {cut['cut']['from_item'] + k}) has no truck curves on the route: cut before it", file=sys.stderr)
            cut = cut_route(route, args.from_item, cut["cut"]["from_item"] + k)
            route_file.write_text(json.dumps(cut, separators=(",", ":")), encoding="utf-8", newline="\n")
            continue
        (maps / f"{name}.log").write_text(out, encoding="utf-8", newline="\n")
        break
    graph = json.loads(graph_file.read_text(encoding="utf-8"))
    summary = graph_summary(graph)
    junctions = maps / f"{name}.junctions.json"
    if summary["junction_items"] and (not junctions.exists() or args.force):
        run(base + ["--dump-junction", ",".join(summary["junction_items"])], out=junctions)
    starts = lane_starts(graph, x, y)
    turns = []
    if junctions.exists():
        for v in turn_offs(graph, json.loads(junctions.read_text(encoding="utf-8")), cut):
            f = maps / f"{name}-t{v['prefab_index']}n{v['node_index']}.route.json"
            r = v.pop("route")
            r.pop("goal", None)
            r["polyline"] = []
            f.write_text(json.dumps(r, separators=(",", ":")), encoding="utf-8", newline="\n")
            turns.append(dict(v, route=f.resolve().relative_to(ROOT).as_posix(), name=f.name[: -len(".route.json")]))
    strip = {
        "name": name,
        "source_route": Path(args.route).resolve().relative_to(ROOT).as_posix() if Path(args.route).resolve().is_relative_to(ROOT) else args.route,
        "cut": cut["cut"],
        "route": route_file.resolve().relative_to(ROOT).as_posix(),
        "graph": graph_file.resolve().relative_to(ROOT).as_posix(),
        "junctions": junctions.resolve().relative_to(ROOT).as_posix() if junctions.exists() else None,
        "route_length_m": cut["length_m"],
        "start": [round(x, 2), round(y, 2), round(h, 2)],
        "lane_starts": starts,
        "end_reason": graph.get("route", {}).get("end_reason"),
        **{k: v for k, v in summary.items() if k != "junction_items"},
        "junction_items": len(summary["junction_items"]),
        "turn_routes": turns,
    }
    (maps / f"{name}.strip.json").write_text(json.dumps(strip, indent=1), encoding="utf-8", newline="\n")
    print(json.dumps({k: v for k, v in strip.items() if k not in ("lane_starts",)}))
    return strip


EXTRACTOR = ROOT / "research/map_objects/build/extract/Release/net10.0/map_objects_extract.dll"
OBJECTS_MARGIN_M = 40   # the LiDAR grid reaches 20 m to each side


def lane_points(graph: dict, step_m: float = 10.0) -> list[list[float]]:
    """One lane point per step_m cube: where the static objects are wanted."""
    seen: dict[tuple, list[float]] = {}
    for lane in graph["lanes"]:
        for p in lane["points"]:
            seen.setdefault(tuple(round(v / step_m) for v in p[:3]), p[:3])
    return list(seen.values())


def objects(args) -> list[str]:
    """Write <n>.objects.bin (the static map objects near the strip's lanes) for the strips and name it in <n>.strip.json."""
    maps = Path(args.maps)

    def one(name: str) -> str | None:
        f = maps / f"{name}.strip.json"
        strip = json.loads(f.read_text(encoding="utf-8"))
        out = maps / f"{name}.objects.bin"
        if out.exists() and strip.get("static_world") and not args.force:
            return None
        graph = json.loads((ROOT / strip["graph"]).read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "path.json"
            path.write_text(json.dumps({"points": lane_points(graph)}), encoding="utf-8")
            part = out.with_suffix(".part")
            run([str(args.dotnet), str(EXTRACTOR), "--game", args.game, "--path", str(path), "--mesh", str(part), "--margin-m", str(OBJECTS_MARGIN_M)])
            part.replace(out)
        strip["static_world"] = out.resolve().relative_to(ROOT).as_posix()
        f.write_text(json.dumps(strip, indent=1), encoding="utf-8", newline="\n")
        print(name, out.stat().st_size // 1_000_000, "MB", flush=True)
        return name

    with ThreadPoolExecutor(args.jobs) as pool:
        return [n for n in pool.map(one, args.strips.split(",")) if n]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("cut")
    c.add_argument("--route", required=True)
    c.add_argument("--out", required=True)
    m = sub.add_parser("make")
    m.add_argument("--route", required=True)
    m.add_argument("--name", required=True)
    m.add_argument("--maps", required=True)
    m.add_argument("--provider", default=str(DEFAULT_PROVIDER))
    m.add_argument("--game", default=DEFAULT_GAME)
    m.add_argument("--dotnet", default=str(DEFAULT_DOTNET))
    m.add_argument("--sdmap-cache", default=None)
    m.add_argument("--force", action="store_true")
    for p in (c, m):
        p.add_argument("--from-item", type=int, default=0)
        p.add_argument("--to-item", type=int, default=None)
    r = sub.add_parser("c1route")
    r.add_argument("--graph", required=True)
    r.add_argument("--junctions", required=True)
    r.add_argument("--signals", default=None)
    r.add_argument("--name", required=True)
    r.add_argument("--maps", required=True)
    o = sub.add_parser("objects")
    o.add_argument("--maps", required=True)
    o.add_argument("--strips", required=True)
    o.add_argument("--jobs", type=int, default=2)
    o.add_argument("--game", default=DEFAULT_GAME)
    o.add_argument("--dotnet", default=str(DEFAULT_DOTNET))
    o.add_argument("--force", action="store_true")
    i = sub.add_parser("info")
    i.add_argument("--strip", required=True)
    args = ap.parse_args()
    if args.cmd == "cut":
        route = json.loads(Path(args.route).read_text(encoding="utf-8"))
        cut = cut_route(route, args.from_item, args.to_item)
        Path(args.out).write_text(json.dumps(cut, separators=(",", ":")), encoding="utf-8", newline="\n")
        print(json.dumps(cut["cut"] | {"length_m": cut["length_m"], "items": len(cut["items"])}))
    elif args.cmd == "make":
        make(args)
    elif args.cmd == "objects":
        objects(args)
    elif args.cmd == "c1route":
        graph = json.loads(Path(args.graph).read_text(encoding="utf-8"))
        route = c1_route(graph, json.loads(Path(args.junctions).read_text(encoding="utf-8")))
        maps = Path(args.maps)
        maps.mkdir(parents=True, exist_ok=True)
        route_file = maps / f"{args.name}.route.json"
        route_file.write_text(json.dumps(route, indent=1), encoding="utf-8", newline="\n")
        rel = lambda f: Path(f).resolve().relative_to(ROOT).as_posix()
        sx, sy = graph["route"]["start"]
        summary = graph_summary(graph)
        turns = []
        for v in turn_offs(graph, json.loads(Path(args.junctions).read_text(encoding="utf-8")), route):
            f = maps / f"{args.name}-t{v['prefab_index']}n{v['node_index']}.route.json"
            f.write_text(json.dumps(v.pop("route"), indent=1), encoding="utf-8", newline="\n")
            turns.append(dict(v, route=rel(f), name=f.name[: -len(".route.json")]))
        strip = {"name": args.name, "source_route": "c1", "route": rel(route_file), "graph": rel(args.graph), "junctions": rel(args.junctions),
                 "signals": rel(args.signals) if args.signals else None, "route_length_m": graph["route"].get("length_m"),
                 "start": None, "lane_starts": lane_starts(graph, sx, sy), "end_reason": graph["route"].get("end_reason"),
                 **{k: v for k, v in summary.items() if k != "junction_items"}, "junction_items": len(summary["junction_items"]),
                 "route_prefabs": len(route["items"]), "route_missing_prefabs": route["c1_missing_prefabs"], "turn_routes": turns}
        (maps / f"{args.name}.strip.json").write_text(json.dumps(strip, indent=1), encoding="utf-8", newline="\n")
        print(json.dumps({k: v for k, v in strip.items() if k != "lane_starts"}))
    else:
        print(Path(args.strip).read_text(encoding="utf-8"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
