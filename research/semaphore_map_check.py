"""Joins the semaphores the game holds in memory (world probe dump) to the map's prefab
descriptor semaphores (map provider --dump-semaphores-near / --dump-semaphores).

Usage:
    py -3 research/semaphore_map_check.py <map dump json> [--probe <world-*.json>] [--instances <semaphore-instances.json>]

Without --probe the newest research/live/*/world-*.json is used; without --instances the
semaphore-instances.json beside the probe dump, if present. Prints a short table and writes
semaphore-map-check.json next to the probe dump.

Coordinates: the probe dump is in game coordinates (x, y up, z); the map dump carries both
game and ROS world ([x, -z] plus height). Distances here are on the game ground plane (x, z).
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import pathlib
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
MATCH_M = 0.5  # a locator this close to a memory semaphore is the same object


def flat(p):
    return (p[0], p[2])


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def qdot(a, b):
    """|cos| of the angle between two rotations (1 = same; q and -q are the same rotation)."""
    return abs(sum(x * y for x, y in zip(a, b)))


def newest_probe() -> pathlib.Path:
    dumps = sorted((REPO / "research" / "live").glob("*/world-*.json"), key=lambda p: (p.parent.name, p.name))
    if not dumps:
        sys.exit("no research/live/*/world-*.json")
    return dumps[-1]


def best_mapping(numbers, locators):
    """Assignment of memory numbers to distinct descriptor list indices with the least summed distance."""
    best = None
    idx = list(range(len(locators)))
    for perm in itertools.permutations(idx, len(numbers)):
        cost = sum(dist(numbers[k][1], locators[perm[k]]["xz"]) for k in range(len(numbers)))
        if best is None or cost < best[0]:
            best = (cost, perm)
    return best[1] if best else ()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map_dump")
    ap.add_argument("--probe")
    ap.add_argument("--instances")
    a = ap.parse_args()
    probe_path = pathlib.Path(a.probe) if a.probe else newest_probe()
    probe = json.loads(probe_path.read_text(encoding="utf-8"))
    mapd = json.loads(pathlib.Path(a.map_dump).read_text(encoding="utf-8"))
    inst_path = pathlib.Path(a.instances) if a.instances else probe_path.parent / "semaphore-instances.json"
    instances = json.loads(inst_path.read_text(encoding="utf-8")) if inst_path.exists() else None
    enum = mapd.get("semaphore_type_values", {})
    enum_name = {v: k for k, v in enum.items()}

    prefabs = {p["uid"]: p for p in mapd["prefabs"]}
    for p in prefabs.values():
        for s in p.get("semaphores") or []:
            s["xz"] = flat(s["position"]["game"])

    # Memory semaphores by prefab.
    by_prefab: dict[str, list] = {}
    loose = []
    for m in probe["semaphores"]:
        origin = next((o for o in m["origins"] if o.get("prefab_uid")), None)
        entry = {"number": origin["semaphore_id"] if origin else None, "xz": flat(m["placement"]["world_xyz"]),
                 "world_xyz": m["placement"]["world_xyz"], "quat": m["placement"].get("quaternion_wxyz"), "kind": m.get("kind"),
                 "state": (m.get("light") or {}).get("state") or (m.get("gate") or {}).get("state"), "distance_m": m.get("distance_m")}
        if origin:
            by_prefab.setdefault(origin["prefab_uid"], []).append(entry)
        else:
            loose.append(entry)

    result = {"probe": str(probe_path.relative_to(REPO)) if probe_path.is_relative_to(REPO) else str(probe_path),
              "map_dump": str(a.map_dump), "instances": str(inst_path) if instances else None,
              "match_m": MATCH_M, "semaphore_type_values": enum, "prefabs": [], "gates": []}
    print(f"probe {probe_path.name}, map dump {pathlib.Path(a.map_dump).name}" + (f", instances {inst_path.name}" if instances else ""))
    print(f"{'prefab':16} {'model':28} {'mem':>3} {'id->d':>6} {'idx->d':>6} {'nearest (list idx/id d)':28} q")
    totals = {"id": 0, "index": 0, "n": 0, "separating": 0}
    for uid, mems in sorted(by_prefab.items()):
        p = prefabs.get(uid)
        rec = {"uid": uid, "model": p and p["descriptor"], "memory": [], "conclusion": None}
        if p is None or not p.get("semaphores"):
            rec["conclusion"] = "prefab not in the map dump"
            result["prefabs"].append(rec)
            print(f"{uid} not in the map dump")
            continue
        locs = p["semaphores"]
        model = (p["descriptor"] or "").rsplit("/", 1)[-1]
        id_ok = idx_ok = True
        for m in sorted(mems, key=lambda m: m["number"]):
            near = sorted(locs, key=lambda s: dist(s["xz"], m["xz"]))
            by_id = [s for s in locs if s["semaphore_id"] == m["number"]]
            by_idx = locs[m["number"]] if m["number"] < len(locs) else None
            d_id = min((dist(s["xz"], m["xz"]) for s in by_id), default=None)
            d_idx = dist(by_idx["xz"], m["xz"]) if by_idx else None
            id_ok &= d_id is not None and d_id < MATCH_M
            idx_ok &= d_idx is not None and d_idx < MATCH_M
            q = qdot(m["quat"], near[0]["quaternion_wxyz_game"]) if m["quat"] else None
            # This semaphore separates the hypotheses when its list index differs from its SemaphoreId.
            separating = bool(by_id) and all(s["index"] != s["semaphore_id"] for s in by_id)
            totals["n"] += 1
            totals["id"] += d_id is not None and d_id < MATCH_M
            totals["index"] += d_idx is not None and d_idx < MATCH_M
            totals["separating"] += separating
            nearest = [{"index": s["index"], "semaphore_id": s["semaphore_id"], "type": s["type"], "type_value": s.get("type_value"),
                        "profile": s["profile"], "distance_m": round(dist(s["xz"], m["xz"]), 3)} for s in near[:2]]
            rec["memory"].append({"number": m["number"], "world_xyz": m["world_xyz"], "state": m["state"], "nearest": nearest,
                                  "distance_to_semaphore_id_m": None if d_id is None else round(d_id, 3),
                                  "distance_to_list_index_m": None if d_idx is None else round(d_idx, 3),
                                  "quaternion_abs_dot_nearest": None if q is None else round(q, 4), "separates_id_from_index": separating})
            f = lambda v: "  -  " if v is None else f"{v:6.2f}"
            print(f"{uid} {model[:28]:28} {m['number']:>3} {f(d_id)} {f(d_idx)} "
                  + " ".join(f"{s['index']}/{s['semaphore_id']} {s['distance_m']:.2f}" for s in nearest).ljust(28) + (f" {q:.3f}" if q is not None else ""))
        numbers = [(m["number"], m["xz"]) for m in mems]
        perm = best_mapping(numbers, locs)
        mapping = [{"number": numbers[k][0], "list_index": locs[perm[k]]["index"], "semaphore_id": locs[perm[k]]["semaphore_id"],
                    "residual_m": round(dist(numbers[k][1], locs[perm[k]]["xz"]), 3)} for k in range(len(numbers))]
        rec["conclusion"] = ("number == SemaphoreId and == list index (not separable here)" if id_ok and idx_ok
                             else "number == SemaphoreId" if id_ok else "number == list index" if idx_ok else "neither")
        rec["best_mapping_by_position"] = mapping
        # Locators per SemaphoreId and memory entries per id.
        per_id = {}
        for s in locs:
            per_id.setdefault(s["semaphore_id"], []).append(s["index"])
        rec["locators_per_semaphore_id"] = {str(k): v for k, v in sorted(per_id.items())}
        rec["memory_entries_per_number"] = {str(k): sum(1 for m in mems if m["number"] == k) for k in sorted({m["number"] for m in mems})}
        curve_ids = sorted({c["semaphore_id"] for c in p.get("curves") or []})
        rec["semaphore_ids_on_curves"] = curve_ids
        seen = {m["number"] for m in mems}
        rec["descriptor_semaphores_without_memory_entry"] = [
            {"index": s["index"], "semaphore_id": s["semaphore_id"], "type": s["type"], "type_value": s.get("type_value"), "profile": s["profile"],
             "profile_slot_type": s.get("profile_slot_type"), "on_a_curve": s["semaphore_id"] in curve_ids}
            for s in locs if s["semaphore_id"] not in seen]
        # Locators whose id has a memory entry but which are not where that entry is (several locators per id).
        rec["descriptor_locators_not_at_their_memory_entry"] = [
            {"index": s["index"], "semaphore_id": s["semaphore_id"], "distance_m": round(min(dist(s["xz"], m["xz"]) for m in mems if m["number"] == s["semaphore_id"]), 3)}
            for s in locs if s["semaphore_id"] in seen and min(dist(s["xz"], m["xz"]) for m in mems if m["number"] == s["semaphore_id"]) >= MATCH_M]
        result["prefabs"].append(rec)
        print(f"  -> {rec['conclusion']}; by position: " + ", ".join(f"{x['number']}->idx{x['list_index']}/id{x['semaphore_id']} {x['residual_m']:.2f}m" for x in mapping))
        if rec["descriptor_semaphores_without_memory_entry"]:
            print("     descriptor semaphores with no memory entry: " + ", ".join(
                f"idx{s['index']}/id{s['semaphore_id']} {s['type']}({s['type_value']}) {s['profile']} slot {s['profile_slot_type']}{' on curve' if s['on_a_curve'] else ' no curve'}"
                for s in rec["descriptor_semaphores_without_memory_entry"]))

    # Raw semaphore array (array order, number, second_u32).
    if instances:
        print("\nraw arrays (array index: number, second_u32 | descriptor list index, type(value) of the locator at that place)")
        result["instances"] = []
        for pi in instances["prefabs"]:
            p = prefabs.get(pi["prefab_uid"])
            rows = []
            for e in pi["entries"]:
                xz = flat(e["world_xyz"])
                loc = min(p["semaphores"], key=lambda s: dist(s["xz"], xz)) if p and p.get("semaphores") else None
                rows.append({"array_index": e["index"], "number": e["number"], "second_u32": e["second_u32"],
                             "second_u32_as_type": enum_name.get(e["second_u32"]),
                             "locator_list_index": loc and loc["index"], "locator_semaphore_id": loc and loc["semaphore_id"],
                             "locator_type": loc and loc["type"], "locator_type_value": loc and loc.get("type_value"),
                             "locator_profile_slot_type": loc and loc.get("profile_slot_type"),
                             "second_u32_equals_profile_slot_type": bool(loc and loc.get("profile_slot_type")) and enum.get(loc["profile_slot_type"]) == e["second_u32"],
                             "locator_distance_m": loc and round(dist(loc["xz"], xz), 3)})
            order_ids = [s["semaphore_id"] for s in (p or {}).get("semaphores") or []]
            result["instances"].append({"prefab_uid": pi["prefab_uid"], "array_size": pi.get("array_size"), "entries": rows,
                                        "descriptor_id_order": order_ids,
                                        "array_order_is_descriptor_order_prefix": [r["number"] for r in rows] == order_ids[:len(rows)]})
            print(f"{pi['prefab_uid']} descriptor ids in list order {order_ids}")
            for r in rows:
                print(f"   [{r['array_index']}] number {r['number']} second {r['second_u32']} ({r['second_u32_as_type']}) | "
                      f"list idx {r['locator_list_index']} id {r['locator_semaphore_id']} {r['locator_type']}({r['locator_type_value']}) "
                      f"profile slot {r['locator_profile_slot_type']}({enum.get(r['locator_profile_slot_type'] or '')}) {r['locator_distance_m']} m")

    # Barriers without a prefab uid: nearest descriptor locator, nearest prefab node, map Gate items.
    print("\ngates without a prefab uid")
    nodes = [(q["uid"], q.get("model"), q.get("descriptor"), i, flat(n["game"])) for q in list(mapd["prefabs"]) + list(mapd.get("other_prefabs", []))
             for i, n in enumerate(q.get("nodes") or [])]
    locators = [(q["uid"], s) for q in mapd["prefabs"] for s in q.get("semaphores") or []]
    for g in loose:
        loc = min(locators, key=lambda x: dist(x[1]["xz"], g["xz"]), default=None)
        node = min(nodes, key=lambda x: dist(x[4], g["xz"]), default=None)
        close = {}
        for x in sorted(nodes, key=lambda x: dist(x[4], g["xz"])):
            if x[0] not in close and len(close) < 3:
                close[x[0]] = {"prefab": x[0], "descriptor": x[2], "node": x[3], "distance_m": round(dist(x[4], g["xz"]), 2),
                               "has_semaphores": any(q["uid"] == x[0] and q.get("semaphores") for q in mapd["prefabs"])}
        item = min(mapd.get("gate_items", []), key=lambda x: dist(flat(x["position"]["game"]), g["xz"]), default=None)
        rec = {"world_xyz": g["world_xyz"], "kind": g["kind"], "state": g["state"], "distance_from_truck_m": g["distance_m"],
               "nearest_locator": loc and {"prefab": loc[0], "index": loc[1]["index"], "semaphore_id": loc[1]["semaphore_id"], "type": loc[1]["type"],
                                           "distance_m": round(dist(loc[1]["xz"], g["xz"]), 2)},
               "nearest_prefab_node": node and {"prefab": node[0], "model": node[1], "descriptor": node[2], "node": node[3], "distance_m": round(dist(node[4], g["xz"]), 2)},
               "nearest_prefabs": list(close.values()),
               "nearest_gate_item": item and {"uid": item["uid"], "model": item["model"], "distance_m": round(dist(flat(item["position"]["game"]), g["xz"]), 2)}}
        result["gates"].append(rec)
        print(f"  ({g['world_xyz'][0]:.1f}, {g['world_xyz'][2]:.1f}) {g['distance_m']:.0f} m: nearest locator "
              + (f"{loc[0]} idx{loc[1]['index']}/id{loc[1]['semaphore_id']} {rec['nearest_locator']['distance_m']} m" if loc else "none")
              + "; prefabs by nearest node: " + ", ".join(f"{c['prefab']} {(c['descriptor'] or '').rsplit('/', 1)[-1]} n{c['node']} {c['distance_m']} m" for c in close.values())
              + (f"; Gate item {item['uid']} {rec['nearest_gate_item']['distance_m']} m" if item else "; no Gate map item in the dump area"))

    result["summary"] = totals
    print(f"\nmemory semaphores {totals['n']}: at SemaphoreId locator {totals['id']}, at list-index locator {totals['index']}, "
          f"separating (list index != id) {totals['separating']}")
    out = probe_path.parent / "semaphore-map-check.json"
    out.write_text(json.dumps(result, indent=1), encoding="utf-8", newline="\n")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
