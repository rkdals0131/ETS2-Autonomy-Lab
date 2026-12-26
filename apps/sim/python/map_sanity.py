"""Audit C1 strips before training or evaluation. Positions in metres, headings in degrees."""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/"tools"))
from catalog.development import development


def distance(p, q):
    return math.hypot(p[0]-q[0], p[1]-q[1])


def heading(a, b):
    return math.degrees(math.atan2(b[1]-a[1], b[0]-a[0]))


def project(xy, points):
    best = (math.inf, 0., 0.)
    s = 0.
    for a, b in zip(points, points[1:]):
        length = distance(a, b)
        if not length:
            continue
        dx, dy = b[0]-a[0], b[1]-a[1]
        t = min(1., max(0., ((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/length**2))
        best = min(best, (distance(xy, (a[0]+t*dx, a[1]+t*dy)), s+t*length, heading(a, b)))
        s += length
    return best


def self_crossing(points):
    # Sweep on x. Only proper crossings count. Adjacent segments share an endpoint.
    def side(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])

    active = []
    for lo, hi, i in sorted((min(a[0], b[0]), max(a[0], b[0]), i)
                            for i, (a, b) in enumerate(zip(points, points[1:]))):
        active = [(end, j) for end, j in active if end >= lo]
        a, b = points[i:i+2]
        for _, j in active:
            c, d = points[j:j+2]
            if abs(i-j) > 1 and side(a, b, c)*side(a, b, d) < 0 and side(c, d, a)*side(c, d, b) < 0:
                return i, j
        active.append((hi, i))


def reachable(lanes, start, route_only=False):
    todo, seen = [start], set()
    while todo:
        uid = todo.pop()
        if uid in seen or uid not in lanes:
            continue
        lane = lanes[uid]
        if lane.get("player_blocked") or lane.get("small_vehicles_only"):
            continue
        if route_only and not lane.get("route_item", lane.get("on_route")):
            continue
        seen.add(uid)
        todo.extend(lane.get("next", []))
        todo.extend((lane.get("left"), lane.get("right")))
    return seen


def audit(graph, start, goal, *, front=4.658, width=2.55, axle=7.937, radius=4.0, speed_kmh=30.):
    """Structural errors block use. Geometry warnings need review with the articulated plant."""
    issues = []
    lanes = {}
    stops = defaultdict(list)

    def note(kind, uid, detail, hard=False):
        issues.append(dict(level="error" if hard else "warning", kind=kind, lane=uid, detail=detail))

    for lane in graph["lanes"]:
        uid = lane["id"]
        pts = lane["points"]
        if uid in lanes:
            note("duplicate_id", uid, uid, True)
        if (len(pts) < 2 or not math.isfinite(lane["length_m"]) or lane["length_m"] <= 0
                or not math.isfinite(lane["width_m"]) or any(len(p) < 2 for p in pts)
                or not all(math.isfinite(v) for p in pts for v in p[:2])):
            note("geometry", uid, "invalid length or coordinates", True)
            continue
        lanes[uid] = lane
        if lane["width_m"] < width:
            note("clearance", uid, lane["width_m"], lane["width_m"] <= 0)
        if lane.get("on_route") and not lane.get("next"):
            note("route_end", uid, "verify this is the destination")
        elif not lane.get("next"):
            note("dead_end", uid, "strip boundary or terminal lane")
        if lane.get("player_blocked"):
            note("wall", uid, lane["player_blocked"])
        if hit := self_crossing(pts):
            note("self_crossing", uid, hit)
        tight = math.inf
        for a, b in zip(pts, pts[1:]):
            if distance(a, b) == 0:
                note("duplicate_point", uid, a, True)
                break
        for a, b, c in zip(pts, pts[1:], pts[2:]):
            angle = math.radians(heading(b, c)-heading(a, b))
            if math.cos(angle) < 0 and abs(math.sin(angle)) < 1e-6:
                tight = 0.
            elif abs(math.sin(angle)) > 1e-6:
                tight = min(tight, distance(a, c)/(2*abs(math.sin(angle))))
        # Steady turn, kingpin on centre line. Trailer axle cuts inside by R-sqrt(R²-L²).
        if tight < radius:
            note("turn_radius", uid, tight)
        elif math.isfinite(tight) and tight-math.sqrt(max(0., tight*tight-axle*axle)) > (lane["width_m"]-width)/2:
            note("trailer_sweep", uid, tight)
    for uid, lane in lanes.items():
        for key, other in (("left", "right"), ("right", "left"), ("next", "prev"), ("prev", "next")):
            ids = lane.get(key)
            for target in (ids if isinstance(ids, list) else [ids] if ids is not None else []):
                if target not in lanes:
                    note("missing_"+key, uid, target, True)
                    continue
                dest = lanes[target]
                back = dest.get(other)
                if uid not in (back if isinstance(back, list) else [back]):
                    note("asymmetric_"+key, uid, target, True)
                if key != "next":
                    continue
                a, b = lane["points"][-2:]
                c, d = dest["points"][:2]
                gap = distance(b, c)
                turn = abs(math.remainder(heading(a, b)-heading(c, d), 360))
                if gap > width/2 or turn > 30:
                    note("joint", uid, dict(target=target, gap=gap, angle=turn))
                # The TrajectoryModel corridor adds 3 m on both sides in junctions (sim_world.hpp).
                # A 13.6 m trailer can still be in the turn when the tractor reaches the road.
                if lane["kind"] == "junction" and dest["kind"] == "road":
                    loss = 3 + (lane["width_m"] - dest["width_m"])/2
                    # Project the last trailer length onto the outgoing normal. This estimates
                    # the exposure to a straight corridor switch, not a measured encroachment.
                    back = 0.
                    normal = math.radians(heading(c, d))
                    for prev, at in zip(lane["points"][-2::-1], lane["points"][:0:-1]):
                        back += distance(prev, at)
                        if back >= 13.6-1.2:
                            break
                    lateral = abs((prev[1]-c[1])*math.cos(normal)-(prev[0]-c[0])*math.sin(normal))
                    if loss > (dest["width_m"]-width)/2 and lane.get("on_route"):
                        note("corridor_step", uid, dict(target=target, half_width_loss_m=loss))
                    if loss > 0 and lateral > (dest["width_m"]-width)/2:
                        note("junction_exit", uid, dict(target=target, half_width_loss_m=loss,
                                                       centre_offset_m=lateral))
                if lane["width_m"]-dest["width_m"] > (lane["width_m"]-width)/2:
                    note("narrowing", uid, target)
        for record in lane.get("semaphores", []) + lane.get("stop_lines", []):
            stops[uid].append(record["s"])
            if record.get("lane", uid) not in lanes or not 0 <= record["s"] <= lane["length_m"]+.01:
                note("stop_reference", uid, record, True)
            if record.get("s_locator", record["s"]) < record["s"]:
                note("reversed_stop", uid, record)
    for record in graph.get("signals", []) + graph.get("stop_lines", []):
        uid = record["lane"]
        if uid not in lanes or not 0 <= record["s"] <= lanes[uid]["length_m"]:
            note("stop_reference", uid, record, True)
        else:
            stops[uid].append(record["s"])
            if record.get("s_locator", record["s"]) < record["s"]:
                note("reversed_stop", uid, record)

    def finish(**values):
        return dict(ok=not any(x["level"] == "error" for x in issues),
                    counts=dict(Counter(x["kind"] for x in issues)), issues=issues, **values)

    if not lanes:
        note("empty", "", "no usable lanes", True)
        return finish()
    poses = {k: project(start, x["points"]) for k, x in lanes.items()}
    facing = [k for k, (_, _, h) in poses.items() if abs(math.remainder(h-start[2], 360)) < 90]
    first = min(facing or lanes, key=lambda k: poses[k][0])
    offset, s, h = poses[first]
    lane = lanes[first]
    # Reachability permits instantaneous lateral edges. At spawn, compare the
    # actual approach length with the signal time for successive lane changes.
    if lane.get("route_item") and not lane.get("on_route"):
        for side in ("left", "right"):
            target, visited = lane, {first}
            while target.get(side) in lanes and target[side] not in visited:
                target = lanes[target[side]]
                if target.get("player_blocked") or target.get("small_vehicles_only"):
                    break
                if target.get("on_route"):
                    available = lane["length_m"]-s
                    signalling = len(visited)*3.*speed_kmh/3.6
                    if available < signalling:
                        note("spawn_exit", first, dict(side=side, lanes=len(visited),
                                                       approach_m=available, signal_m=signalling))
                    break
                visited.add(target["id"])
    yaw = abs(math.remainder(h-start[2], 360))
    if offset > lane["width_m"]/2 or yaw > 30:
        note("spawn", first, [offset, yaw], True)
    for kind, positions in (("stop", stops[first]), ("end", [lane["length_m"]]),
                            ("wall", [lane["player_blocked"]["s"]] if lane.get("player_blocked") else [])):
        for pos in positions:
            if s <= pos < s+front:
                note("spawn_"+kind, first, pos-s-front, kind != "end" or not lane.get("next"))
    dist = {k:project(goal, x["points"])[0] for k, x in lanes.items()}
    spine = {lane.get("item", k) for k, lane in lanes.items() if lane.get("route_item")}
    marked = {lane.get("item", k) for k, lane in lanes.items() if lane.get("on_route")}
    for item in sorted(spine-marked):
        note("route_flag_gap", item, "no lane marked on route", True)
    candidates = [k for k in lanes if lanes[k].get("on_route")]
    last = min(candidates or lanes, key=dist.get)
    legal = reachable(lanes, first)
    target = {k for k in candidates or lanes
              if lanes[k].get("item", k) == lanes[last].get("item", last) and dist[k] < 10}
    if not target.intersection(legal):
        note("unreachable", last, dist[last], True)
    elif not target.intersection(reachable(lanes, first, True)):
        note("route_break", first, last, True)
    if not candidates:
        note("no_route", first, "no route flags")
    return finish(spawn_end_m=lane["length_m"]-s-front,
                  spawn_stop_m=min((v-s-front for v in stops[first] if v >= s), default=None),
                  start_lane=first, goal_lane=last, nearest_m=min((dist[k] for k in legal), default=None),
                  offset_m=offset, heading_error_deg=yaw, reachable=len(legal))


def check(path, index=0):
    strip = load(path)
    graph = load(ROOT / strip["graph"])
    return audit(graph, strip["lane_starts"][index], graph["route"]["goal"])


def load(path):
    if not development(path.resolve()):
        raise ValueError("Development maps only")
    return json.loads(path.read_text(encoding="utf-8-sig"))


def check_run(row):
    """Use the actual command pose and route, not an arbitrary entry of the strip."""
    args = row["args"]
    graph = load(ROOT / args[args.index("--graph")+1])
    if "--start" in args:
        start = list(map(float, args[args.index("--start")+1].split(",")))
    else:
        from city_strips import lane_starts
        start = lane_starts(graph, *graph["route"]["start"][:2])[row.get("lane", 0)]
    goal = graph["route"]["goal"]
    if "--route" in args:
        route = load(ROOT / args[args.index("--route")+1])
        if route.get("polyline"):
            goal = route["polyline"][-1][:2]
        elif not route.get("items"):
            raise ValueError("Missing GPS route polyline")
    speed = float(args[args.index("--start-speed")+1]) if "--start-speed" in args else 30.
    return audit(graph, start, goal, speed_kmh=speed)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("strips", nargs="+", type=Path)
    p.add_argument("--lane", type=int, default=0)
    p.add_argument("--plan", action="store_true", help="inputs are development run plans")
    args = p.parse_args()
    failed = False
    for path in args.strips:
        for row in load(path)["runs"] if args.plan else [None]:
            result = check_run(row) if row else check(path, args.lane)
            name = row["name"] if row else str(path)
            print(json.dumps(dict(strip=name, **result), ensure_ascii=False))
            failed |= not result["ok"]
    raise SystemExit(int(failed))
