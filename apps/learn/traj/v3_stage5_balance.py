"""Stage 5B training visits and capped pairs. Run from the repository root."""
import argparse
from collections import Counter, defaultdict
import math
from pathlib import Path
import random
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from traj import v3_stage5_data as data
from city_strips import _at, _cum
from map_sanity import check, check_run, load

KINDS = ("multi_exit", "start", "oscillation", "turn", "merge")


def starts(graph):
    """Use only the forward route. Do not start behind a wall or on a small-vehicle lane."""
    lanes = {lane["id"]: lane for lane in graph["lanes"]}
    exits, signals = [], []
    for lane in lanes.values():
        if (lane["kind"] != "road" or not lane.get("route_item")
                or lane.get("player_blocked") or lane.get("small_vehicles_only")):
            continue
        points = lane["points"]
        if lane["on_route"]:
            for light in lane["semaphores"]:
                if light["s"] >= 25:
                    signals.append((points, max(10., light["s"]-35.)))
        elif lane["length_m"] >= 65:
            for side in ("left", "right"):
                adjacent = lanes.get(lane.get(side))
                if adjacent and not adjacent["on_route"]:
                    target = lanes.get(adjacent.get(side))
                    if target and target["on_route"]:
                        exits.append((points, 10.))
                        break
    return signals, exits


def pose(item):
    points, at = item
    p, angle = _at(points, _cum(points), at)
    return [p[0], p[1], math.degrees(angle)]


def visits(model, rounds, seed):
    runs = []
    for index, name in enumerate(data.cf.v3_collect.TRAIN):
        path = data.cf.REPO / "apps/sim/out" / ("maps-"+name[:3]) / (name+".strip.json")
        data.cf.check_split("train", name, path)
        if not check(path)["ok"]:
            continue
        strip = load(path)
        signals, exits = starts(load(data.cf.REPO / strip["graph"]))
        for cycle in range(rounds):
            rng = random.Random(seed+cycle*1000+index)
            rng.shuffle(signals)
            rng.shuffle(exits)
            # Cover every strip. Rotate the signal approaches and lateral ranks across seeds.
            positions = [("start", 0, p) for p in [*map(pose, signals), *strip["lane_starts"]]]
            positions.extend(("exit", 30, pose(point)) for point in exits)
            counts = Counter()
            for purpose, speed, start in positions:
                if counts[purpose] >= (1 if purpose == "start" else 4):
                    continue
                run_seed = seed + cycle*1000 + index*10 + sum(counts.values())
                key = f"{name}-{purpose}-{run_seed}"
                args = []
                for k in ("graph", "junctions", "route", "signals"):
                    if strip.get(k):
                        args.extend(["--"+k, strip[k]])
                args.extend(["--map-name", name, "--start", ",".join(map(str, start)),
                             "--seed", str(run_seed), "--start-speed", str(speed), "--set-speed", "90",
                             "--seconds", "45", "--ets2-parity", "--overtake", "auto",
                             "--density", str((6, 10, 14)[run_seed % 3]), "--spawn-route", "360",
                             "--spawn-branch", "160", "--ai-style", data.cf.STYLES[(run_seed//3) % 3]])
                row = dict(name=key, base=key, strip=name, seed=run_seed, policy="v3", rig="single",
                           args=args, phase=1, model=str(model), dump=True, neural_args="", route_kind="own")
                data.checked("train", row)
                report = check_run(row)
                if report["ok"] and "spawn_exit" not in report["counts"]:
                    counts[purpose] += 1
                    runs.append(row)
            if not counts["start"]:
                raise ValueError(f"No valid spawn on {name}")
    return runs

def select(rows, cap, seed):
    """Apply each cap independently, visiting each strip once before repeating it."""
    rng = random.Random(seed)
    pools = {k: defaultdict(list) for k in KINDS}
    for row, cases in rows:
        for case in cases:
            if case["kind"] in pools:
                pools[case["kind"]][row["strip"]].append(dict(case, row=row))
    result = []
    for kind, by_strip in pools.items():
        for entries in by_strip.values():
            rng.shuffle(entries)
        remaining = cap
        while remaining and by_strip:
            names = list(by_strip)
            rng.shuffle(names)
            for name in names[:remaining]:
                result.append(by_strip[name].pop())
                remaining -= 1
                if not by_strip[name]:
                    del by_strip[name]
        print(kind, cap-remaining, "of", cap, flush=True)
    return result


def collect(folder, out, model, jobs, cap, seed, check_assertive=False):
    import torch
    from traj import v3_stage5_branches as branches
    from catalog.development import read_plan
    torch.set_num_threads(1)
    parents, rows = {}, []
    for row in read_plan(folder / "plan.json")["runs"]:
        data.checked("train", row)
        args = row["args"]
        name = row["strip"]
        strip = load(data.cf.REPO / "apps/sim/out" / ("maps-"+name[:3]) / (name+".strip.json"))
        for key in ("graph", "route", "junctions", "signals"):
            path = args[args.index("--"+key)+1] if "--"+key in args else None
            if path != strip.get(key):
                raise ValueError(f"{name}: different {key}")
        if (data.cf.REPO / row["model"]).resolve() != model.resolve() or row.get("neural_args"):
            raise ValueError("Use the same RAW checkpoint for parent and continuation")
        report = check_run(row)
        if not report["ok"] or "spawn_exit" in report["counts"]:
            raise ValueError(row["name"])
        source = folder / row["name"]
        parents[row["name"]] = source
        cases = branches.extract("train", row, source, out)
        print(row["name"], Counter(c["kind"] for c in cases), flush=True)
        rows.append((row, cases))
    selected = select(rows, cap, seed)
    data.save(out/"train-branches.json", selected)
    branches.drive("train", model, jobs, selected, root=out, sources=parents, check_assertive=check_assertive)
    if check_assertive:
        selected = branches.traffic_groups("train", selected, out, parents).get("stable", [])
    valid = [c for c in selected if data.pack_pair("train", c, out, origin=parents[c["source"]])]
    data.save(out/"train-observed.json", valid)
    print("observed", Counter(c["kind"] for c in valid))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--rounds", type=int, default=1)
    parser.add_argument("--seed", type=int, default=570000)
    parser.add_argument("--visits", type=Path, help="collect from a completed vec_eval directory")
    parser.add_argument("--check-assertive", action="store_true")
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--cap", type=int, default=12, help="maximum pairs per kind (700 for Stage 5B)")
    args = parser.parse_args()
    if args.visits:
        collect(args.visits, args.out, args.model, args.jobs, args.cap, args.seed, args.check_assertive)
    else:
        data.save(args.out, dict(runs=visits(args.model, args.rounds, args.seed)))
