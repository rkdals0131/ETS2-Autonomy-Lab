"""Checks a lane graph file (docs/37, contract C1, version 1) written by the map provider's
--export-lane-graph, and prints its summary.

Usage:
    py -3 research/lane_graph_check.py <lane graph json> [--json]

Exit code 0 when every check passes, 1 when the file is broken (the problems are listed first),
2 when it cannot be read. --json prints the summary as one JSON line instead of the table.

Checks (docs/37 "내보내는 쪽이 지킬 것"):
- format, version, frame_id, the route header, unique lane ids, field types;
- every next, prev, left, right, entries and exits id names a lane of the file;
- next/prev and left/right are symmetric; next_offset_m has one value per next;
- joints: end of a lane to the start of each next within 0.5 m on the ground plane, or within 6 m
  where next_offset_m gives the offset (and the gap matches it within 0.05 m);
- points: at least 2, at most 5 m apart, length_m equal to the polyline length;
- side lane groups (left/right chains): one road item, as many lanes as lanes_in_group, ranks
  0..n-1 from the left, lengths within 5 % of each other (with room for the lateral spacing on a
  curved road, see LENGTH_TOLERANCE); junction lanes have no side lanes and lanes_in_group 1;
- entries have no prev, exits have no next;
- from the strip's start to its end there is a path along next through on_route lanes only, or, when
  the route needs a lane change, through the strip's own lanes (route_item) along next and left/right
  (--strict: only the first counts; see the comment at search()).

Summary: lanes (road, junction), their total length, the route path's length, the places along it
where the lane count changes, side branches, semaphores.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import pathlib
import sys

JOIN_M = 0.5          # joint without an offset
OFFSET_JOIN_M = 6.0   # joint with next_offset_m
OFFSET_MATCH_M = 0.05
MAX_SPACING_M = 5.0
LENGTH_SHARE = 0.05   # side lanes' lengths within 5 % ...
# ... or within the length a lateral spacing adds on a curved road (the lanes of a road share its
# reference curve; a lane d m further out on a curve turning by a radians is d * a longer). The
# file cannot be checked against 5 % alone on short curved city roads (docs/37 says 5 %).
LENGTH_TOLERANCE_M = 0.5
SEMAPHORE_TYPES = {"traffic_light", "toll_gate"}
KINDS = {"road", "junction"}
SOURCES = {"sdmap", "game", "none"}


def dist2(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def dist3(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def heading_change(points):
    """Total absolute heading change along a polyline (radians, ground plane)."""
    total, last = 0.0, None
    for a, b in zip(points, points[1:]):
        if dist2(a, b) < 1e-6:
            continue
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        if last is not None:
            d = (h - last + math.pi) % (2 * math.pi) - math.pi
            total += abs(d)
        last = h
    return total


class Problems:
    def __init__(self):
        self.by_kind = collections.OrderedDict()

    def add(self, kind, text):
        self.by_kind.setdefault(kind, []).append(text)

    def __bool__(self):
        return bool(self.by_kind)

    def count(self):
        return sum(len(v) for v in self.by_kind.values())

    def lines(self, per_kind=8):
        out = []
        for kind, items in self.by_kind.items():
            out.append(f"{kind}: {len(items)}")
            out += [f"  {t}" for t in items[:per_kind]]
            if len(items) > per_kind:
                out.append(f"  ... {len(items) - per_kind} more")
        return out


def check(doc, strict=False):
    """Returns (problems, summary) for a parsed lane graph file."""
    p = Problems()
    if not isinstance(doc, dict):
        p.add("format", "the file is not a JSON object")
        return p, {}
    if doc.get("format") != "ets2-lane-graph":
        p.add("format", f"format is {doc.get('format')!r}, not 'ets2-lane-graph'")
    if doc.get("version") != 1:
        p.add("format", f"version is {doc.get('version')!r}, this checker reads 1")
    if doc.get("frame_id") != "world":
        p.add("format", f"frame_id is {doc.get('frame_id')!r}")
    route = doc.get("route")
    if not isinstance(route, dict) or route.get("source") not in SOURCES or not isinstance(route.get("length_m"), (int, float)) \
            or not (isinstance(route.get("start"), list) and len(route["start"]) == 2) or not (isinstance(route.get("goal"), list) and len(route["goal"]) == 2):
        p.add("format", f"route header missing or malformed: {route!r}"[:200])
    lanes = doc.get("lanes")
    if not isinstance(lanes, list) or not lanes:
        p.add("format", "no lanes")
        return p, {}
    by_id = {}
    for i, lane in enumerate(lanes):
        lid = lane.get("id") if isinstance(lane, dict) else None
        if not isinstance(lid, str) or not lid:
            p.add("format", f"lane #{i} has no id")
            continue
        if lid in by_id:
            p.add("ids", f"duplicate id {lid}")
        by_id[lid] = lane
    lanes = [l for l in lanes if isinstance(l, dict) and isinstance(l.get("id"), str)]

    def ref(owner, field, value):
        if value is None:
            return None
        if value not in by_id:
            p.add("ids", f"{owner}.{field} names {value!r}, not a lane of the file")
            return None
        return by_id[value]

    # Fields, points, lengths.
    for lane in lanes:
        lid = lane["id"]
        for field, types in (("kind", str), ("item", str), ("rank", int), ("lanes_in_group", int), ("on_route", bool), ("width_m", (int, float)),
                             ("class", str), ("speed_mps", (int, float)), ("length_m", (int, float)), ("points", list), ("next", list), ("prev", list),
                             ("semaphores", list)):
            if not isinstance(lane.get(field), types) or (types is int and isinstance(lane.get(field), bool)):
                p.add("fields", f"{lid}: {field} missing or of the wrong type ({lane.get(field)!r})"[:160])
        for field in ("left", "right"):
            if field not in lane or not (lane[field] is None or isinstance(lane[field], str)):
                p.add("fields", f"{lid}: {field} must be a lane id or null")
        if lane.get("kind") not in KINDS:
            p.add("fields", f"{lid}: kind {lane.get('kind')!r}")
        pts = lane.get("points") if isinstance(lane.get("points"), list) else []
        if len(pts) < 2:
            p.add("points", f"{lid}: {len(pts)} points")
            continue
        if not all(isinstance(q, list) and len(q) == 3 and all(isinstance(v, (int, float)) for v in q) for q in pts):
            p.add("points", f"{lid}: points are not [x, y, z]")
            continue
        length, worst = 0.0, 0.0
        for a, b in zip(pts, pts[1:]):
            d = dist3(a, b)
            length += d
            worst = max(worst, d)
        lane["_length"] = length
        if worst > MAX_SPACING_M + 1e-6:
            p.add("points", f"{lid}: points {worst:.2f} m apart (at most {MAX_SPACING_M})")
        if isinstance(lane.get("length_m"), (int, float)) and abs(lane["length_m"] - length) > 0.005 * length + 0.05:
            p.add("points", f"{lid}: length_m {lane['length_m']} but the points make {length:.2f}")
        if lane.get("kind") == "junction" and (lane.get("left") is not None or lane.get("right") is not None or lane.get("lanes_in_group") != 1):
            p.add("groups", f"{lid}: a junction lane has side lanes or lanes_in_group {lane.get('lanes_in_group')}")
        for s in lane.get("semaphores") or []:
            if not isinstance(s, dict) or s.get("type") not in SEMAPHORE_TYPES or not isinstance(s.get("s"), (int, float)) \
                    or not isinstance(s.get("prefab"), str) or not isinstance(s.get("semaphore"), int) or not isinstance(s.get("semaphore_type"), str):
                p.add("semaphores", f"{lid}: malformed semaphore {s!r}"[:160])
            elif not -1e-6 <= s["s"] <= length + 0.05:
                p.add("semaphores", f"{lid}: semaphore s {s['s']} outside the lane (0-{length:.2f})")
    # Links, symmetry, joints.
    for lane in lanes:
        lid = lane["id"]
        nexts = lane.get("next") if isinstance(lane.get("next"), list) else []
        offsets = lane.get("next_offset_m")
        if offsets is not None and (not isinstance(offsets, list) or len(offsets) != len(nexts) or not all(isinstance(v, (int, float)) and v >= 0 for v in offsets)):
            p.add("links", f"{lid}: next_offset_m {offsets!r} does not match next ({len(nexts)})"[:160])
            offsets = None
        for i, nid in enumerate(nexts):
            other = ref(lid, "next", nid)
            if other is None:
                continue
            if lid not in (other.get("prev") or []):
                p.add("symmetry", f"{lid} -> {nid}: {nid}.prev lacks {lid}")
            if len(lane.get("points") or []) >= 2 and len(other.get("points") or []) >= 2:
                gap = dist2(lane["points"][-1], other["points"][0])
                offset = offsets[i] if offsets else 0
                if offset > 0:
                    if gap > OFFSET_JOIN_M + 1e-6 or abs(gap - offset) > OFFSET_MATCH_M:
                        p.add("joints", f"{lid} -> {nid}: gap {gap:.2f} m, next_offset_m {offset}")
                elif gap > JOIN_M + 1e-6:
                    p.add("joints", f"{lid} -> {nid}: gap {gap:.2f} m without next_offset_m")
        for pid in lane.get("prev") or []:
            other = ref(lid, "prev", pid)
            if other is not None and lid not in (other.get("next") or []):
                p.add("symmetry", f"{pid} -> {lid}: {pid}.next lacks {lid} (in {lid}.prev)")
        for field, back in (("left", "right"), ("right", "left")):
            other = ref(lid, field, lane.get(field))
            if other is not None and other.get(back) != lid:
                p.add("symmetry", f"{lid}.{field} = {other['id']} but {other['id']}.{back} = {other.get(back)}")
    # Side lane groups.
    seen = set()
    for lane in lanes:
        if lane["id"] in seen or lane.get("kind") != "road":
            continue
        head = lane
        for _ in range(len(lanes)):
            left = by_id.get(head.get("left")) if isinstance(head.get("left"), str) else None
            if left is None or left is lane:
                break
            head = left
        group, cur = [], head
        while cur is not None and cur["id"] not in {g["id"] for g in group}:
            group.append(cur)
            cur = by_id.get(cur.get("right")) if isinstance(cur.get("right"), str) else None
        seen.update(g["id"] for g in group)
        ids = ", ".join(g["id"] for g in group)
        if len({g.get("item") for g in group}) > 1:
            p.add("groups", f"side lanes of different items: {ids}")
        if any(g.get("lanes_in_group") != len(group) for g in group):
            p.add("groups", f"{len(group)} side lanes but lanes_in_group {[g.get('lanes_in_group') for g in group]}: {ids}")
        if [g.get("rank") for g in group] != list(range(len(group))):
            p.add("groups", f"ranks {[g.get('rank') for g in group]} from the left: {ids}")
        lengths = [g.get("_length") for g in group if g.get("_length") is not None]
        if len(lengths) == len(group) and len(group) > 1:
            first, last = group[0]["points"][0], group[-1]["points"][0]
            spread = dist2(first, last) * max(heading_change(g["points"]) for g in group)
            allowed = max(LENGTH_SHARE * max(lengths), spread + LENGTH_TOLERANCE_M)
            if max(lengths) - min(lengths) > allowed:
                p.add("groups", f"side lane lengths {min(lengths):.1f}-{max(lengths):.1f} m (allowed {allowed:.1f}): {ids}")
    # Entries and exits.
    entries, exits = doc.get("entries"), doc.get("exits")
    if not isinstance(entries, list) or not isinstance(exits, list):
        p.add("format", "entries or exits missing")
        entries, exits = entries if isinstance(entries, list) else [], exits if isinstance(exits, list) else []
    for lid in entries:
        lane = ref("entries", "", lid)
        if lane is not None and lane.get("prev"):
            p.add("entries", f"entry {lid} has prev {lane['prev']}")
    for lid in exits:
        lane = ref("exits", "", lid)
        if lane is not None and lane.get("next"):
            p.add("entries", f"exit {lid} has next {lane['next']}")
    # A route-only path from the start to the end. docs/37 asks for one along next through on_route
    # lanes only (strict). That needs a route without a lane change: where the route leaves a
    # motorway by a deceleration lane that starts beside the through lanes, no lane continues into
    # that lane (the only on_route one there), and the through lanes beside it are not on_route.
    # So the path is also searched through the strip's own lanes (route_item; on_route in a file
    # without it) along next and left/right, fewest lane changes first; a file without that path
    # is broken, one without the strict path only with --strict.
    def search(member, sideways):
        starts = [e for e in entries if e in by_id and member(by_id[e])]
        ends = {e for e in exits if e in by_id and member(by_id[e])}
        cost = {e: 0 for e in starts}
        came = {e: None for e in starts}
        queue = collections.deque((0, e) for e in starts)
        while queue:
            c, lid = queue.popleft()
            if c > cost.get(lid, math.inf):
                continue
            moves = [(n, 0) for n in by_id[lid].get("next") or []]
            if sideways:
                moves += [(by_id[lid].get(f), 1) for f in ("left", "right")]
            for nid, step in moves:
                if nid in by_id and member(by_id[nid]) and c + step < cost.get(nid, math.inf):
                    cost[nid], came[nid] = c + step, lid
                    if step:
                        queue.append((c + step, nid))
                    else:
                        queue.appendleft((c, nid))
        reached = [e for e in ends if e in cost]
        if not reached:
            return None, None, len(starts), len(ends), len(cost)
        best = min(reached, key=lambda e: cost[e])
        path, cur = [], best
        while cur is not None:
            path.append(by_id[cur])
            cur = came[cur]
        path.reverse()
        return path, cost[best], len(starts), len(ends), len(cost)

    strict_path, _, n_starts, n_ends, n_reached = search(lambda l: l.get("on_route") is True, False)
    has_item = any("route_item" in l for l in lanes)
    item = (lambda l: l.get("route_item") is True) if has_item else (lambda l: l.get("on_route") is True)
    path, lane_changes, i_starts, i_ends, i_reached = search(item, True)
    if strict_path is not None:
        path, lane_changes = strict_path, 0
    if path is None:
        p.add("route", f"no path from the start to the end through the strip's lanes ({'route_item' if has_item else 'on_route'}) along next, left and right: "
                       f"{i_starts} start lanes, {i_ends} end lanes, {i_reached} lanes reached")
        path = []
    if strict_path is None and (strict or path == []):
        p.add("route", f"no path along next through on_route lanes only (docs/37): {n_starts} on_route entries, {n_ends} on_route exits, {n_reached} lanes reached"
                       + (f"; the strip's lanes need {lane_changes} lane changes" if path else ""))
    # Summary.
    changes, last = [], None
    for lane in path:
        if lane.get("kind") != "road":
            continue
        n = lane.get("lanes_in_group")
        if last is not None and n != last[0]:
            changes.append({"at": lane["id"], "from": last[0], "to": n, "x_y": [round(v, 1) for v in lane["points"][0][:2]]})
        last = (n, lane["id"])
    off = [l for l in lanes if not item(l)]
    off_ids = {l["id"] for l in off}
    # Side branches: groups of off-route lanes joined by next/prev/left/right.
    parent = {i: i for i in off_ids}

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for l in off:
        for other in (l.get("next") or []) + (l.get("prev") or []) + [l.get("left"), l.get("right")]:
            if other in off_ids:
                parent[find(l["id"])] = find(other)
    branches = collections.defaultdict(list)
    for i in off_ids:
        branches[find(i)].append(by_id[i])
    keys = {(s.get("prefab"), s.get("semaphore")) for l in lanes for s in l.get("semaphores") or [] if isinstance(s, dict)}
    summary = {
        "lanes": len(lanes),
        "road_lanes": sum(1 for l in lanes if l.get("kind") == "road"),
        "junction_lanes": sum(1 for l in lanes if l.get("kind") == "junction"),
        "lane_length_km": round(sum(l.get("_length", 0) for l in lanes) / 1000, 2),
        "route_length_m": round(route.get("length_m", 0), 1) if isinstance(route, dict) else None,
        "route_path_lanes": len(path),
        "route_path_next_only": strict_path is not None,
        "route_path_lane_changes": lane_changes,
        "route_path_m": round(sum(l.get("_length", 0) for l in path), 1),
        "lane_count_changes": len(changes),
        "lane_count_change_places": changes,
        "on_route_lanes": sum(1 for l in lanes if l.get("on_route")),
        "side_branches": len(branches),
        "side_branch_lanes": len(off),
        "side_branch_m": sorted(round(sum(l.get("_length", 0) for l in b if l.get("kind") == "road") / max(1, max(l.get("lanes_in_group", 1) for l in b)), 1) for b in branches.values()),
        "entries": len(entries),
        "exits": len(exits),
        "next_offsets": sum(1 for l in lanes for v in (l.get("next_offset_m") or []) if v > 0),
        "semaphores": sum(len(l.get("semaphores") or []) for l in lanes),
        "semaphore_keys": len(keys),
        "problems": p.count(),
    }
    return p, summary


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("file")
    ap.add_argument("--json", action="store_true", help="print the summary as one JSON line")
    ap.add_argument("--strict", action="store_true", help="require the path along next through on_route lanes only (docs/37 as written)")
    args = ap.parse_args(argv)
    path = pathlib.Path(args.file)
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        print(f"cannot read {path}: {e}", file=sys.stderr)
        return 2
    problems, summary = check(doc, strict=args.strict)
    summary = {"file": str(path), "bytes": path.stat().st_size, **summary}
    if problems:
        print(f"BROKEN: {problems.count()} problems in {path}", file=sys.stderr)
        for line in problems.lines():
            print(line, file=sys.stderr)
    if args.json:
        print(json.dumps(summary))
    else:
        for k, v in summary.items():
            if k == "lane_count_change_places":
                for c in v:
                    print(f"  lane count {c['from']} -> {c['to']} at {c['at']} {c['x_y']}")
            else:
                print(f"{k}: {v}")
        print("OK" if not problems else "FAILED")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
