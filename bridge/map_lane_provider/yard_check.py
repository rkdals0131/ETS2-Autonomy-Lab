"""Checks the provider's yard files (--export-yard, docs/42 C6) against the research extraction they were moved from
(research/yard_parking, S24: yards/*.json from extract/, out/scen/*.json from make_scenarios.py), and the catalog
(--export-yard-catalog) against the research company list (out/companies.csv). Standard library only; reads only.

    py -3 bridge/map_lane_provider/yard_check.py --yards <export folder> [--catalog <companies.csv>] [--research research/yard_parking]

Per research yard: the same spots (count, depot, difficulty, trailer length and type, uid; position and height within
0.01 m, yaw within 0.01 deg), the same outline and obstacle polygons (count, vertex count, vertices within 0.01 m, in
order), the research gate within 0.5 m of an entrance, the same trigger points. Catalog: 807 rows, the research's
Load spots per company, its unload spots per company (easy + medium + hard + rigid), and its easy, medium and hard
counts where no spot is rigid. Exit code 1 on any difference.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

POS_M = 0.01
YAW_DEG = 0.01
GATE_M = 0.5


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Report:
    def __init__(self):
        self.failed = 0

    def check(self, name, ok, detail=""):
        print(f"{'pass' if ok else 'FAIL'} {name}{': ' + detail if detail else ''}")
        if not ok:
            self.failed += 1


def max_vertex_diff(a, b):
    return max((math.dist(p, q) for p, q in zip(a, b)), default=0.0)


def check_yard(rep, name, research, scen, mine):
    ox, oy = scen["origin"]
    world = lambda p: (p[0] + ox, p[1] + oy)
    rep.check(f"{name}: header", mine.get("format") == "ets2-yard" and mine.get("version") == 1 and mine.get("frame_id") == "world"
              and mine["company"] == research["company"] and mine["city"] == research["city"] and mine["prefab_uid"] == research["prefab_uid"]
              and mine["descriptor"] == research["descriptor"] and mine["model"] == research["model"]
              and math.dist(mine["company_point"], research["company_point"]) <= POS_M,
              f'{mine["company"]} {mine["city"]} {mine["prefab_uid"]} {mine["descriptor"]}')

    # Spots.
    rs, ms = research["spots"], mine["spots"]
    rep.check(f"{name}: spot count", len(rs) == len(ms), f"{len(ms)} / research {len(rs)}")
    worst_pos = worst_yaw = worst_z = 0.0
    fields_ok, detail = True, []
    for r, m in zip(rs, ms):
        depot = r["depot"].lower()
        difficulty = None if depot == "load" else r["difficulty"].lower()
        length = r["trailer_length_m"] or None
        same = (m["index"] == r["index"] and m["uid"] == r["uid"] and m["depot"] == depot and m["trailer_length_m"] == length
                and m["trailer_type"] == r["trailer_type"].lower() and (m["difficulty"] == difficulty or m["difficulty"] == "rigid" and depot == "unload"))
        if m["difficulty"] == "rigid":
            detail.append(f'spot {m["index"]} rigid (map flag {r["difficulty"]})')
        if not same:
            fields_ok = False
            detail.append(f'spot {m["index"]}: {m["depot"]}/{m["difficulty"]}/{m["trailer_length_m"]}/{m["trailer_type"]} vs {depot}/{difficulty}/{length}/{r["trailer_type"]}')
        worst_pos = max(worst_pos, math.dist((m["x"], m["y"]), r["position"]))
        worst_z = max(worst_z, abs(m["z"] - r["height"]))
        worst_yaw = max(worst_yaw, abs(math.degrees(wrap(m["yaw"] - r["yaw"]))))
    rep.check(f"{name}: spot depot, difficulty, length, type, uid", fields_ok, "; ".join(detail))
    rep.check(f"{name}: spot position, height, yaw", worst_pos <= POS_M and worst_z <= POS_M and worst_yaw <= YAW_DEG,
              f"max {worst_pos:.4f} m, z {worst_z:.4f} m, {worst_yaw:.5f} deg")

    # Polygons (make_scenarios.py outlines and blocks, local -> world).
    for key, ref in (("outlines", scen["outlines"]), ("obstacles", scen["blocks"])):
        ref = [[world(p) for p in poly] for poly in ref]
        got = mine[key]
        counts = [len(p) for p in got] == [len(p) for p in ref]
        diff = max((max_vertex_diff(a, b) for a, b in zip(got, ref)), default=0.0)
        rep.check(f"{name}: {key}", len(got) == len(ref) and counts and diff <= POS_M,
                  f"{len(got)} polygons / research {len(ref)}, vertices {sum(map(len, got))} / {sum(map(len, ref))}, max {diff:.4f} m")

    # Entrance: the research gate (its first passing candidate) among the entrances.
    gate = scen["gate"]
    g = world((gate["x"], gate["y"]))
    ents = mine["entrances"]
    if ents:
        k = min(range(len(ents)), key=lambda i: math.dist((ents[i]["x"], ents[i]["y"]), g))
        e = ents[k]
        d = math.dist((e["x"], e["y"]), g)
        why = gate["why"]
        how = "node_joins_road" if why.endswith("joins Road") else "node_joins_prefab" if why.endswith("joins Prefab") else "prefab_exit"
        rep.check(f"{name}: research gate is entrance {k}", d <= GATE_M and e["how"] == how and abs(math.degrees(wrap(e["yaw_in"] - gate["yaw_in"]))) <= 0.5,
                  f"{d:.3f} m, {e['how']} ({why}), yaw_in {math.degrees(e['yaw_in']):.2f} vs {math.degrees(gate['yaw_in']):.2f} deg, {len(ents)} entrance(s): "
                  + ", ".join(f"{x['how']} ({x['x']:.1f}, {x['y']:.1f})" for x in ents))
    else:
        rep.check(f"{name}: research gate is an entrance", False, "no entrance")

    # Trigger points.
    rt, mt = research["triggers"], mine["triggers"]
    diff = max((math.dist((m["x"], m["y"]), r["position"]) for r, m in zip(rt, mt)), default=0.0)
    rep.check(f"{name}: triggers", len(rt) == len(mt) and diff <= POS_M, f"{len(mt)} / research {len(rt)}")


def check_catalog(rep, path, research_csv):
    mine = list(csv.DictReader(open(path, encoding="utf-8")))
    ref = list(csv.DictReader(open(research_csv, encoding="utf-8")))
    rep.check("catalog: company items", len(mine) == len(ref) == 807, f"{len(mine)} / research {len(ref)}")
    total = lambda rows, k: sum(int(r[k]) for r in rows)
    sums = {k: total(mine, k) for k in ("load", "easy", "medium", "hard", "rigid", "entrances")}
    research = {"load": total(ref, "load"), "easy": total(ref, "unload_easy"), "medium": total(ref, "unload_medium"), "hard": total(ref, "unload_hard")}
    print(f"catalog sums: {sums}; research {research}")
    rep.check("catalog: Load spots", sums["load"] == research["load"])
    rep.check("catalog: unload spots (easy + medium + hard + rigid)",
              sums["easy"] + sums["medium"] + sums["hard"] + sums["rigid"] == research["easy"] + research["medium"] + research["hard"])
    by_uid = {r["prefab_uid"]: r for r in ref}
    rows_bad, rigid_rows = [], 0
    for m in mine:
        r = by_uid.get(m["prefab_uid"])
        if r is None:
            rows_bad.append(f'{m["prefab_uid"]} not in research')
            continue
        unload = int(m["easy"]) + int(m["medium"]) + int(m["hard"]) + int(m["rigid"])
        ok = int(m["load"]) == int(r["load"]) and unload == int(r["unload_easy"]) + int(r["unload_medium"]) + int(r["unload_hard"])
        if int(m["rigid"]) == 0:
            ok = ok and (m["easy"], m["medium"], m["hard"]) == (r["unload_easy"], r["unload_medium"], r["unload_hard"])
        else:
            rigid_rows += 1
        if not ok:
            rows_bad.append(f'{m["company"]}.{m["city"]} {m["prefab_uid"]}')
    rep.check("catalog: per company spots", not rows_bad, f"{rigid_rows} companies with rigid spots" + (f"; differ: {', '.join(rows_bad[:10])}" if rows_bad else ""))
    if sums["rigid"] == 0:
        rep.check("catalog: easy, medium, hard sums", (sums["easy"], sums["medium"], sums["hard"]) == (research["easy"], research["medium"], research["hard"]))
    with_entrance = sum(1 for m in mine if int(m["entrances"]) > 0)
    print(f"catalog: {with_entrance} of {len(mine)} companies with an entrance")


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument("--yards", required=True, help="folder of --export-yard files")
    ap.add_argument("--catalog", help="--export-yard-catalog file")
    ap.add_argument("--research", default=os.path.join(here, "..", "..", "research", "yard_parking"))
    a = ap.parse_args()
    rep = Report()
    files = sorted(glob.glob(os.path.join(a.research, "yards", "*.json")))
    rep.check("research yards found", len(files) > 0, f"{len(files)} in {os.path.join(a.research, 'yards')}")
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0]
        mine_file = os.path.join(a.yards, name + ".json")
        scen_file = os.path.join(a.research, "out", "scen", name + ".json")
        if not os.path.exists(mine_file):
            rep.check(f"{name}: exported", False, mine_file)
            continue
        research = json.load(open(f, encoding="utf-8"))
        scen = json.load(open(scen_file, encoding="utf-8"))
        mine = json.load(open(mine_file, encoding="utf-8"))
        check_yard(rep, name, research, scen, mine)
    if a.catalog:
        check_catalog(rep, a.catalog, os.path.join(a.research, "out", "companies.csv"))
    print("yard check: all passed" if rep.failed == 0 else f"yard check: {rep.failed} failed")
    return 0 if rep.failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
