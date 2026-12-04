"""Checks the provider's yard files (--export-yard, docs/42 C6) against the research extraction they were moved from
(research/yard_parking, S24: yards/*.json from extract/, out/scen/*.json from make_scenarios.py), and the catalog
(--export-yard-catalog) against the research company list (out/companies.csv). With --library, a yard library
(--export-yard-library, docs/42 C8) and the entrance lanes of its files; with --lanes, only the entrance lanes of a
folder of yard files; with --graph, those lanes against C1 lane graph files (--export-lane-graph, docs/37) of the same
provider and game version. Standard library only; reads only.

    py -3 bridge/map_lane_provider/yard_check.py --yards <export folder> [--catalog <companies.csv>] [--research research/yard_parking]
    py -3 bridge/map_lane_provider/yard_check.py --library <root>/<game version> [--yards <same folder> --catalog <folder>/companies.csv] [--graph <C1 file> ...]
    py -3 bridge/map_lane_provider/yard_check.py --lanes <folder of yard files> --graph <C1 file> [...]

Per research yard: the same spots (count, depot, difficulty, trailer length and type, uid; position and height within
0.01 m, yaw within 0.01 deg), the same outline and obstacle polygons (count, vertex count, vertices within 0.01 m, in
order), the research gate within 0.5 m of an entrance, the same trigger points. Catalog: 807 rows, the research's
Load spots per company, its unload spots per company (easy + medium + hard + rigid), and its easy, medium and hard
counts where no spot is rigid.
Library: index.json (format, version, game version = folder name) lists every yard file once and repeats its
company, city, uids, company point, spots, entrance and outline counts; each bbox covers the file's outline vertices
(without outlines: the company point), spots and entrances exactly; companies.csv has a row per yard. Entrance lanes
(lanes_in, lanes_out): a C1 id, width > 0, drawn a boolean, at least 2 points, straight steps of 1.5-2 m (2 m along
the line, shorter where it bends; the far end may be closer), at most 40 m, no turn over 120 deg between steps;
lane_ids end (lanes_in) or start (lanes_out) with lane; gap_m is the touching point's distance to the entrance; touch
one of node, way, dead_end, passes, way_m only on way; a passing lane's lanes_in ends where its lanes_out starts.
A note (not a failure) where a lane touching at a yard node within 10 m heads against yaw_in.
Graph: for each entrance lane whose lane_ids are all in a C1 file, the points lie on those lanes (and the joins
between them) within 0.05 m, in their direction, 2 m apart along them (0.01 m; the far end may be closer), and the
touching lane's width is the C1 width in every file where that width comes from a road lane (a junction lane whose
file has no road lane linked to it takes 4.5 m there).
Exit code 1 on any difference.
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import sys

POS_M = 0.01
YAW_DEG = 0.01
GATE_M = 0.5
LANE_STEP_M = 2.0
LANE_SPAN_M = 40.0
ON_GRAPH_M = 0.05
MIN_CHORD_M = 1.5
LANE_ID = re.compile(r"^(r:[0-9a-f]+:[fb]:\d+|j:[0-9a-f]+:\d+|x:[0-9a-f]+:.+)$")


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

    # Polygons (make_scenarios.py outlines and blocks, local -> world). The research blocks are the obstacles and the
    # dropped obstacles together (S45), in their order: each block is the next of one list or the other.
    dropped = [d["points"] for d in mine.get("dropped_obstacles", [])]
    for key, ref in (("outlines", scen["outlines"]), ("obstacles", scen["blocks"])):
        ref = [[world(p) for p in poly] for poly in ref]
        if key == "outlines":
            got = mine[key]
        else:
            got, k, j = [], 0, 0
            for poly in ref:
                near = lambda q: q is not None and len(q) == len(poly) and max_vertex_diff(q, poly) <= POS_M
                a = mine["obstacles"][k] if k < len(mine["obstacles"]) else None
                b = dropped[j] if j < len(dropped) else None
                if near(a) or not near(b) and a is not None:
                    got.append(a); k += 1
                elif b is not None:
                    got.append(b); j += 1
            got += mine["obstacles"][k:] + dropped[j:]
        counts = [len(p) for p in got] == [len(p) for p in ref]
        diff = max((max_vertex_diff(a, b) for a, b in zip(got, ref)), default=0.0)
        extra = f", {len(dropped)} of them dropped ({', '.join(d['why'] for d in mine.get('dropped_obstacles', []))})" if key == "obstacles" and dropped else ""
        rep.check(f"{name}: {key}", len(got) == len(ref) and counts and diff <= POS_M,
                  f"{len(got)} polygons / research {len(ref)}, vertices {sum(map(len, got))} / {sum(map(len, ref))}, max {diff:.4f} m{extra}")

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


def polyline_length(pts):
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def lane_problems(name, yard):
    """Problems of the entrance lanes of one yard file, and counts."""
    problems, counts = [], {"in": 0, "out": 0, "entrances_with_lanes": 0, "bent": 0, "notes": []}
    for k, e in enumerate(yard["entrances"]):
        ent = (e["x"], e["y"])
        if "lanes_in" not in e or "lanes_out" not in e:
            problems.append(f"{name} entrance {k}: no lanes_in / lanes_out")
            continue
        if e["lanes_in"] or e["lanes_out"]:
            counts["entrances_with_lanes"] += 1
        split = {}
        for kind in ("lanes_in", "lanes_out"):
            for j, l in enumerate(e[kind]):
                counts["in" if kind == "lanes_in" else "out"] += 1
                where = f"{name} entrance {k} {kind}[{j}] {l.get('lane')}"
                pts = l.get("pts") or []
                ids = l.get("lane_ids") or []
                if not LANE_ID.match(l.get("lane", "")) or not all(LANE_ID.match(i) for i in ids):
                    problems.append(f"{where}: not a C1 id")
                if not (l.get("width_m", 0) > 0):
                    problems.append(f"{where}: width {l.get('width_m')}")
                if not isinstance(l.get("drawn"), bool):
                    problems.append(f"{where}: drawn {l.get('drawn')}")
                if len(pts) < 2:
                    problems.append(f"{where}: {len(pts)} point(s)")
                    continue
                touching = pts[-1] if kind == "lanes_in" else pts[0]
                if not ids or (ids[-1] if kind == "lanes_in" else ids[0]) != l["lane"]:
                    problems.append(f"{where}: lane_ids {ids} do not {'end' if kind == 'lanes_in' else 'start'} with the lane")
                # 2 m apart along the C1 centre line (--graph checks that); here the straight distance, shorter where
                # the line bends between two points: at most 2 m, at least MIN_CHORD_M. The far end (first point of
                # lanes_in, last of lanes_out) may be closer.
                steps = [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
                inner = steps[1:] if kind == "lanes_in" else steps[:-1]
                end = steps[0] if kind == "lanes_in" else steps[-1]
                if any(not (MIN_CHORD_M <= d <= LANE_STEP_M + 0.002) for d in inner) or not (0 < end <= LANE_STEP_M + 0.002):
                    problems.append(f"{where}: steps {min(steps):.3f}-{max(steps):.3f} m")
                if inner and min(inner) < LANE_STEP_M - 0.002:
                    counts["bent"] += 1
                if polyline_length(pts) > LANE_SPAN_M + 0.01:
                    problems.append(f"{where}: {polyline_length(pts):.2f} m long")
                for i in range(len(pts) - 2):
                    turn = abs((heading(pts[i + 1], pts[i + 2]) - heading(pts[i], pts[i + 1]) + math.pi) % (2 * math.pi) - math.pi)
                    if math.degrees(turn) > 120:
                        problems.append(f"{where}: turns {math.degrees(turn):.0f} deg at point {i + 1}")
                        break
                if abs(math.dist(touching, ent) - l.get("gap_m", -1)) > 0.011:
                    problems.append(f"{where}: gap_m {l.get('gap_m')} but the touching point is {math.dist(touching, ent):.3f} m from the entrance")
                touch = l.get("touch")
                if touch not in ("node", "way", "dead_end", "passes") or (touch == "way") != (l.get("way_m") is not None):
                    problems.append(f"{where}: touch {touch}, way_m {l.get('way_m')}")
                if touch == "passes":
                    split.setdefault(l["lane"], {})[kind] = touching
                if touch == "node" and l["gap_m"] <= 10:
                    # The lane's heading at the yard node against the entrance's inward direction (yaw_in: the inward
                    # normal of the nearest outline, which may be another polygon than the one the node leads into):
                    # a note, not a failure.
                    a, b = (pts[-2], pts[-1]) if kind == "lanes_in" else (pts[0], pts[1])
                    h = heading(a, b) - e["yaw_in"]
                    into = math.cos(h)
                    if (kind == "lanes_in" and into <= 0) or (kind == "lanes_out" and into >= 0):
                        counts["notes"].append(f"{where}: heads {'out of' if kind == 'lanes_in' else 'into'} the yard at the node "
                                               f"({math.degrees(heading(a, b)):.0f} deg against yaw_in {math.degrees(e['yaw_in']):.0f})")
        for lane, ends in split.items():
            if len(ends) == 2 and math.dist(ends["lanes_in"], ends["lanes_out"]) > 0.002:
                problems.append(f"{name} entrance {k} {lane}: passing lane split at two points")
    return problems, counts


def check_library(rep, folder):
    index_file = os.path.join(folder, "index.json")
    if not os.path.exists(index_file):
        rep.check("library: index.json", False, index_file)
        return {}
    index = json.load(open(index_file, encoding="utf-8"))
    version = os.path.basename(os.path.normpath(folder))
    rep.check("library: index header", index.get("format") == "ets2-yard-index" and index.get("version") == 1 and index.get("game_version") == version
              and isinstance(index.get("created"), str) and isinstance(index.get("provider"), str),
              f'{index.get("format")} {index.get("version")} game {index.get("game_version")} (folder {version}), provider {index.get("provider")}')
    entries = index.get("yards", [])
    listed = [x["file"] for x in entries]
    on_disk = sorted(f for f in os.listdir(folder) if f.endswith(".json") and f != "index.json")
    rep.check("library: index lists every yard file once", sorted(listed) == on_disk and len(set(listed)) == len(listed),
              f"{len(listed)} listed, {len(on_disk)} files")
    differ, boxes, versions = [], [], []
    yards = {}
    for x in entries:
        path = os.path.join(folder, x["file"])
        if not os.path.exists(path):
            continue
        y = json.load(open(path, encoding="utf-8"))
        yards[x["file"]] = y
        if y.get("game_version") != index.get("game_version"):
            versions.append(x["file"])
        same = all(x[k] == y[k] for k in ("company", "city", "company_item_uid", "prefab_uid", "company_point")) \
            and x["entrances"] == len(y["entrances"]) and x["outlines"] == len(y["outlines"]) \
            and x["spots"] == [{k: s[k] for k in ("index", "depot", "difficulty", "x", "y", "yaw")} for s in y["spots"]]
        if not same:
            differ.append(x["file"])
        pts = [p for o in y["outlines"] for p in o] if y["outlines"] else [y["company_point"]]
        pts += [[s["x"], s["y"]] for s in y["spots"]] + [[e["x"], e["y"]] for e in y["entrances"]]
        box = [min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts)]
        if x["bbox"] != box:
            boxes.append(f'{x["file"]} {x["bbox"]} vs {box}')
    rep.check("library: index entries repeat their files (names, uids, company point, spots, counts)", not differ, ", ".join(differ[:5]))
    rep.check("library: bbox covers outlines (else the company point), spots and entrances, no margin", not boxes, "; ".join(boxes[:3]))
    rep.check("library: every file has the index's game version", not versions, ", ".join(versions[:5]))
    csv_file = os.path.join(folder, "companies.csv")
    if os.path.exists(csv_file):
        rows = list(csv.DictReader(open(csv_file, encoding="utf-8")))
        keys = sorted((r["company"], r["city"], r["prefab_uid"]) for r in rows)
        want = sorted((x["company"], x["city"], x["prefab_uid"]) for x in entries)
        rep.check("library: companies.csv has a row per yard", keys == want, f"{len(rows)} rows, {len(entries)} yards")
    else:
        rep.check("library: companies.csv", False, csv_file)
    return yards


def check_lanes(rep, yards):
    problems, totals = [], {"in": 0, "out": 0, "entrances_with_lanes": 0, "entrances": 0, "bent": 0, "notes": []}
    for name, y in sorted(yards.items()):
        p, c = lane_problems(name, y)
        problems += p
        for k in c:
            totals[k] += c[k]
        totals["entrances"] += len(y["entrances"])
    print(f"lanes: {totals['entrances_with_lanes']} of {totals['entrances']} entrances with lanes; lanes_in {totals['in']}, lanes_out {totals['out']}; "
          f"{totals['bent']} with a straight step under 2 m (the line bends)")
    for n in totals["notes"]:
        print(f"note {n}")
    rep.check("lanes: ids, widths, 2 m steps, 40 m, no reversal, ends, gap, touch", not problems,
              f"{len(problems)} problem(s)" + ("; " + "; ".join(problems[:8]) if problems else ""))


def inside(poly, q):
    """Even-odd rule (YardExport.Inside)."""
    x, y = q
    c = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[i - 1]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def edge_distance(poly, q):
    return min(project([poly[i - 1], poly[i]], q)[1] for i in range(len(poly)))


SPOT_AXIS_M = (2, 6.8, 11.6)
ENTRANCE_AXIS_M = (0.5, 1.5, 2.5, 3.5, 4.5)
RULE_TOL_M = 0.005   # the file's rounding: a point this near an edge may fall either way
RIG_BACK_M, RIG_FRONT_M, RIG_HALF_M, RIG_SHARE = 0.3, 21.5, 1.6, 0.4   # YardExport.RigBox, RigShare


def overlap_area(poly, box):
    """Area of poly inside the convex counter-clockwise box (Sutherland-Hodgman, YardExport.Overlap)."""
    cut = list(poly)
    for i in range(len(box)):
        if not cut:
            break
        a, b = box[i], box[(i + 1) % len(box)]
        side = lambda p: (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        def cross(p, q):
            t = side(p) / (side(p) - side(q))
            return (p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)
        src, cut = cut, []
        prev = src[-1]
        for cur in src:
            if side(cur) >= 0:
                if side(prev) < 0:
                    cut.append(cross(prev, cur))
                cut.append(cur)
            elif side(prev) >= 0:
                cut.append(cross(prev, cur))
            prev = cur
    if len(cut) < 3:
        return 0.0
    return abs(sum(cut[i - 1][0] * cut[i][1] - cut[i][0] * cut[i - 1][1] for i in range(len(cut)))) / 2


def rig_box(s):
    c, n = math.cos(s["yaw"]), math.sin(s["yaw"])
    return [(s["x"] + u * c - v * n, s["y"] + u * n + v * c) for u, v in
            ((-RIG_BACK_M, -RIG_HALF_M), (RIG_FRONT_M, -RIG_HALF_M), (RIG_FRONT_M, RIG_HALF_M), (-RIG_BACK_M, RIG_HALF_M))]


def drop_why(poly, yard):
    """The provider's obstacle rule (YardExport.DropWhy: spot, entrance, custom_spot, spot_box, marker) on the file's
    values: (why, why) with the points near an edge counted out (strict) and in (loose), and the rig box share 0.05 m2
    above (strict) or below (loose) 40 %."""
    def count(points):
        strict = loose = 0
        for q in points:
            near = edge_distance(poly, q) <= RULE_TOL_M
            if inside(poly, q):
                loose += 1
                strict += not near
            elif near:
                loose += 1
        return strict, loose
    def axis(s, ds):
        c, n = math.cos(s["yaw"]), math.sin(s["yaw"])
        return [(s["x"] + d * c, s["y"] + d * n) for d in ds]
    custom = [s for s in yard["spots"] if s.get("ppd_type") == "custom"]
    other = [s for s in yard["spots"] if s.get("ppd_type") != "custom"]
    need = RIG_SHARE * (RIG_BACK_M + RIG_FRONT_M) * 2 * RIG_HALF_M
    shares = [overlap_area(poly, rig_box(s)) for s in other + custom]
    m = yard.get("marker")
    whys = []
    for mode in (0, 1):
        tol = 0.05 if mode == 0 else -0.05
        if any(count(axis(s, SPOT_AXIS_M))[mode] >= 2 for s in other):
            why = "spot"
        elif any(count(axis({"x": e["x"], "y": e["y"], "yaw": e["yaw_in"]}, ENTRANCE_AXIS_M))[mode] >= 1 for e in yard["entrances"]):
            why = "entrance"
        elif any(count(axis(s, SPOT_AXIS_M))[mode] >= 2 for s in custom):
            why = "custom_spot"
        elif any(a >= need + tol for a in shares):
            why = "spot_box"
        elif isinstance(m, dict) and count([(m["x"], m["y"])])[mode] >= 1:
            why = "marker"
        else:
            why = None
        whys.append(why)
    return whys


def check_c6_extras(rep, yards):
    """The fields S45 added to C6: obstacle_colors, dropped_obstacles (and the rule again), marker, entrances[].yaw_in_by."""
    problems, whys, sources, turned = [], {}, {}, 0
    for name, y in sorted(yards.items()):
        cols = y.get("obstacle_colors")
        if not isinstance(cols, list) or len(cols) != len(y["obstacles"]) or not all(isinstance(c, int) and (c & 7) != 1 for c in cols):
            problems.append(f"{name}: obstacle_colors {cols if not isinstance(cols, list) else len(cols)} for {len(y['obstacles'])} obstacles (ints, none Light)")
        for k, d in enumerate(y.get("dropped_obstacles") or []):
            if len(d.get("points", [])) < 3 or not isinstance(d.get("color"), int) or (d["color"] & 7) == 1:
                problems.append(f"{name} dropped {k}: points {len(d.get('points', []))}, color {d.get('color')}")
            whys[d.get("why")] = whys.get(d.get("why"), 0) + 1
            strict, loose = drop_why(d["points"], y)
            if d.get("why") not in (strict, loose):
                problems.append(f"{name} dropped {k}: why {d.get('why')}, the rule gives {strict}/{loose}")
        if "dropped_obstacles" not in y:
            problems.append(f"{name}: no dropped_obstacles")
        for k, o in enumerate(y["obstacles"]):
            strict, _ = drop_why(o, y)
            if strict is not None:
                problems.append(f"{name} obstacle {k}: kept but the rule gives {strict}")
        m = y.get("marker")
        if not (isinstance(m, dict) and all(isinstance(m.get(k), (int, float)) for k in ("x", "y", "z")) and m.get("source") in ("comp_off", "company_point")):
            problems.append(f"{name}: marker {m}")
        else:
            sources[m["source"]] = sources.get(m["source"], 0) + 1
            if m["source"] == "company_point" and (math.dist((m["x"], m["y"]), y["company_point"]) > 0.001 or abs(m["z"] - y["height_m"]) > 0.001):
                problems.append(f"{name}: marker company_point {m} vs {y['company_point']} {y['height_m']}")
        for k, e in enumerate(y["entrances"]):
            if e.get("yaw_in_by") not in ("outline", "lanes"):
                problems.append(f"{name} entrance {k}: yaw_in_by {e.get('yaw_in_by')}")
            turned += e.get("yaw_in_by") == "lanes"
    kept = sum(len(y["obstacles"]) for y in yards.values())
    print(f"c6 extras: {len(yards)} yards, obstacles kept {kept}, dropped {dict(sorted(whys.items(), key=str))}; marker {dict(sorted(sources.items()))}; yaw_in from lanes {turned}")
    rep.check("c6 extras: obstacle_colors, dropped_obstacles (the rule again on the file's values), marker, yaw_in_by", not problems,
              f"{len(problems)} problem(s)" + ("; " + "; ".join(problems[:8]) if problems else ""))


def project(pts, p):
    """Arc length and distance of the nearest point of polyline pts to p."""
    best, arc = (0.0, math.dist(pts[0], p)), 0.0
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        dd = dx * dx + dy * dy
        t = 0.0 if dd == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / dd))
        q = (a[0] + dx * t, a[1] + dy * t)
        d = math.dist(p, q)
        if d < best[1]:
            best = (arc + t * math.sqrt(dd), d)
        arc += math.sqrt(dd)
    return best


def check_graph(rep, yards, graph_files):
    lanes, widths = {}, {}
    versions = set()
    for f in graph_files:
        g = json.load(open(f, encoding="utf-8"))
        versions.add(g.get("game_version"))
        mine = {l["id"]: l for l in g["lanes"]}
        for l in g["lanes"]:
            lanes[l["id"]] = l
            # A junction lane's C1 width is that of a road lane it links to in the same file, else 4.5 m: compare
            # only where the file has such a road lane.
            near = [mine[n] for n in (l.get("next") or []) + (l.get("prev") or []) if n in mine]
            if l["kind"] == "road" or any(n["kind"] == "road" for n in near):
                widths.setdefault(l["id"], set()).add(l["width_m"])
    yard_versions = {y.get("game_version") for y in yards.values()}
    print(f"graph: {len(lanes)} C1 lanes from {len(graph_files)} file(s), game {sorted(versions)}; yards {sorted(yard_versions)}")
    compared, touching, problems = 0, 0, []
    for name, y in sorted(yards.items()):
        for k, e in enumerate(y["entrances"]):
            for kind in ("lanes_in", "lanes_out"):
                for j, l in enumerate(e.get(kind, [])):
                    if l["lane"] in lanes:
                        touching += 1
                        if any(abs(w - l["width_m"]) > 0.006 for w in widths.get(l["lane"], ())):
                            problems.append(f"{name} {k} {kind}[{j}] {l['lane']}: width {l['width_m']} vs C1 {sorted(widths[l['lane']])}")
                    if not all(i in lanes for i in l["lane_ids"]):
                        continue
                    compared += 1
                    line = []
                    for i in l["lane_ids"]:
                        line += [p[:2] for p in lanes[i]["points"]]
                    worst, last, back, arcs = 0.0, -1.0, 0.0, []
                    for p in l["pts"]:
                        s, d = project(line, p)
                        worst = max(worst, d)
                        back = max(back, last - s)
                        last = max(last, s)
                        arcs.append(s)
                    # 2 m apart along the C1 lanes (the far end may be closer)
                    steps = [arcs[i + 1] - arcs[i] for i in range(len(arcs) - 1)]
                    inner = steps[1:] if kind == "lanes_in" else steps[:-1]
                    if worst > ON_GRAPH_M or back > ON_GRAPH_M or any(abs(d - LANE_STEP_M) > 0.01 for d in inner):
                        problems.append(f"{name} {k} {kind}[{j}] {l['lane']}: {worst:.3f} m off the C1 lanes, {back:.3f} m backwards, "
                                        f"steps along them {min(steps):.3f}-{max(steps):.3f} m")
    print(f"graph: {touching} entrance lanes name a lane of the files; {compared} lie wholly on them")
    rep.check("graph: entrance lanes on the C1 lanes of the same ids (within 0.05 m, same direction, 2 m apart along them, same width)", compared > 0 and not problems,
              f"{compared} compared" + ("; " + "; ".join(problems[:6]) if problems else ""))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument("--yards", help="folder of --export-yard files (or of a library): compared with the research yards")
    ap.add_argument("--catalog", help="--export-yard-catalog file")
    ap.add_argument("--library", help="a library folder (<root>/<game version>) of --export-yard-library")
    ap.add_argument("--lanes", help="a folder of yard files: only the entrance lane checks (and --graph), no research comparison")
    ap.add_argument("--graph", nargs="+", default=[], help="C1 lane graph files (--export-lane-graph) to compare the entrance lanes with")
    ap.add_argument("--research", default=os.path.join(here, "..", "..", "research", "yard_parking"))
    a = ap.parse_args()
    if not a.yards and not a.library and not a.lanes:
        ap.error("give --yards, --library or --lanes")
    rep = Report()
    if a.yards:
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
    yards = {}
    if a.library:
        yards = check_library(rep, a.library)
    elif a.lanes:
        yards = {os.path.basename(f): json.load(open(f, encoding="utf-8")) for f in sorted(glob.glob(os.path.join(a.lanes, "*.json"))) if os.path.basename(f) != "index.json"}
    elif a.yards and (a.graph or any("lanes_in" in e for f in glob.glob(os.path.join(a.yards, "*.json"))
                                     for e in json.load(open(f, encoding="utf-8")).get("entrances", []))):
        yards = {os.path.basename(f): json.load(open(f, encoding="utf-8")) for f in sorted(glob.glob(os.path.join(a.yards, "*.json"))) if os.path.basename(f) != "index.json"}
    if yards:
        check_lanes(rep, yards)
        check_c6_extras(rep, yards)
    if a.graph:
        check_graph(rep, yards, a.graph)
    print("yard check: all passed" if rep.failed == 0 else f"yard check: {rep.failed} failed")
    return 0 if rep.failed == 0 else 1

if __name__ == "__main__":
    sys.exit(main())
