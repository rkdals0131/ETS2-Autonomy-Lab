"""Yard JSON (extract/, yards/*.json) -> planning scenarios for yard_sim (out/scen/<yard>.json + .grid).

Free space (assumption A2 in README): inside the yard outline (the UI map polygons coloured Light, which
the descriptor draws over roads), plus the UI map road lines of the yard buffered by 2.5 m, plus a
straight entry corridor outside the gate; minus every other UI map polygon (buildings, docks, green
areas). Fixed objects without a UI map shape (fences, posts, props) are not known: there is no parser
for the collision models (docs/41 D9).

Gate: a control node joined to a road or prefab, or a UI map exit point (prefab_exit), on the outline
and with a road or prefab nav curve of the neighbourhood within 15 m. The start is the rig straight
along the inward normal, the tractor's front bumper 3 m inside the outline (A3).

Coordinates are local: world [SCS X, -SCS Z] minus the company point.

    apps/learn/.venv-cuda/Scripts/python research/yard_parking/make_scenarios.py
"""
import argparse
import glob
import json
import math
import os

import numpy as np
from matplotlib.path import Path

HERE = os.path.dirname(os.path.abspath(__file__))
RES = 0.1
ROAD_HALF = 2.5        # m, UI map road line half width taken as free
CORRIDOR = (24.0, 4.5)  # m outward length, half width of the entry corridor
FRONT_INSIDE = 3.0     # m, front bumper inside the outline at the start
TRACTOR_FRONT = 4.658  # m, rear point (drive axle) to front bumper (junction_turn model)


def polygons(yard):
    """Closed loops of the UI map polygon points: (colour, [index...])."""
    mp = yard["map_points"]
    seen, loops = set(), []
    for p in mp:
        if p["road_size"] != "Polygon" or p["index"] in seen:
            continue
        loop, cur, prev = [], p["index"], None
        while cur not in loop:
            loop.append(cur)
            nb = [n for n in mp[cur]["neighbors"] if 0 <= n < len(mp) and mp[n]["road_size"] == "Polygon" and n != prev]
            if not nb:
                break
            prev, cur = cur, nb[0]
        seen.update(loop)
        if len(loop) >= 3:
            loops.append((p["color"], loop))
    return loops


def road_lines(yard):
    mp = yard["map_points"]
    out = []
    for p in mp:
        if p["road_size"] == "Polygon":
            continue
        for n in p["neighbors"]:
            if 0 <= n < len(mp) and n > p["index"] and mp[n]["road_size"] != "Polygon":
                out.append((p["position"], mp[n]["position"]))
    return out


def seg_dist(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    t = 0 if dx == dy == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy), (ax + t * dx, ay + t * dy), (dx, dy)


def gate(yard, outlines):
    """(point, inward unit normal, why) of the entrance."""
    ctx = yard.get("context", {})
    others = [r["points"] for r in ctx.get("roads", [])] + [c["points"] for c in ctx.get("curves", [])]

    def near_traffic(p, r=15):
        return any(math.dist(p, q) < r for pts in others for q in pts)

    def on_outline(p):
        best = None
        for poly in outlines:
            for i in range(len(poly)):
                d, foot, (dx, dy) = seg_dist(p, poly[i], poly[(i + 1) % len(poly)])
                if best is None or d < best[0]:
                    best = (d, foot, (dx, dy), poly)
        return best

    cands = []
    for n in yard["nodes"]:
        if n["joins"] in ("Road", "Prefab"):
            cands.append((n["position"], f'node {n["index"]} joins {n["joins"]}'))
    for p in yard["map_points"]:
        if p["road_size"] != "Polygon" and p["prefab_exit"] and not p["neighbors"]:
            cands.append((p["position"], f'UI map exit point {p["index"]}'))
    for pos, why in cands:
        d, foot, (dx, dy), poly = on_outline(pos)
        if d > 3 or not near_traffic(pos):
            continue
        L = math.hypot(dx, dy)
        n = (-dy / L, dx / L)
        path = Path(poly)
        if not path.contains_point((foot[0] + 2 * n[0], foot[1] + 2 * n[1])):
            n = (-n[0], -n[1])
        return foot, n, why
    raise RuntimeError(f'{yard["company"]} {yard["city"]}: no gate among {cands}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--yards", default=os.path.join(HERE, "yards"))
    ap.add_argument("--out", default=os.path.join(HERE, "out", "scen"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    for f in sorted(glob.glob(os.path.join(a.yards, "*.json"))):
        yard = json.load(open(f, encoding="utf-8"))
        name = os.path.splitext(os.path.basename(f))[0]
        ox, oy = yard["company_point"]
        L = lambda p: (p[0] - ox, p[1] - oy)
        loops = polygons(yard)
        mp = yard["map_points"]
        outlines = [[L(mp[i]["position"]) for i in loop] for col, loop in loops if col == "Light"]
        blocks = [[L(mp[i]["position"]) for i in loop] for col, loop in loops if col != "Light"]
        roads = [(L(p), L(q)) for p, q in road_lines(yard)]
        # Gate in world coordinates for the traffic test, then local.
        g, n, why = gate(yard, [[mp[i]["position"] for i in loop] for col, loop in loops if col == "Light"])
        g = L(g)
        corridor = [(g[0] + s * n[0] + t * -n[1], g[1] + s * n[1] + t * n[0]) for s, t in
                    ((1.0, -CORRIDOR[1]), (1.0, CORRIDOR[1]), (-CORRIDOR[0], CORRIDOR[1]), (-CORRIDOR[0], -CORRIDOR[1]))]
        pts = [p for poly in outlines for p in poly] + corridor
        x0 = math.floor(min(p[0] for p in pts) - 5); x1 = math.ceil(max(p[0] for p in pts) + 5)
        y0 = math.floor(min(p[1] for p in pts) - 5); y1 = math.ceil(max(p[1] for p in pts) + 5)
        nx, ny = int(round((x1 - x0) / RES)), int(round((y1 - y0) / RES))
        xs = x0 + (np.arange(nx) + .5) * RES
        ys = y0 + (np.arange(ny) + .5) * RES
        X, Y = np.meshgrid(xs, ys)
        P = np.column_stack([X.ravel(), Y.ravel()])
        free = np.zeros(P.shape[0], bool)
        for poly in outlines + [corridor]:
            free |= Path(poly).contains_points(P)
        for poly in blocks:
            free &= ~Path(poly).contains_points(P)
        for a_, b_ in roads:
            ax_, ay_ = a_; bx_, by_ = b_
            dx, dy = bx_ - ax_, by_ - ay_
            t = np.clip(((P[:, 0] - ax_) * dx + (P[:, 1] - ay_) * dy) / max(dx * dx + dy * dy, 1e-9), 0, 1)
            free |= np.hypot(P[:, 0] - ax_ - t * dx, P[:, 1] - ay_ - t * dy) <= ROAD_HALF
        blocked = (~free).reshape(ny, nx).astype(np.uint8)  # row = y index
        grid_file = os.path.join(a.out, name + ".grid")
        blocked.tofile(grid_file)
        yaw_in = math.atan2(n[1], n[0])
        rear_point = (g[0] + (FRONT_INSIDE - TRACTOR_FRONT) * n[0], g[1] + (FRONT_INSIDE - TRACTOR_FRONT) * n[1])
        spots = [dict(index=s["index"], depot=s["depot"], difficulty=s["difficulty"], length=s["trailer_length_m"],
                      x=L(s["position"])[0], y=L(s["position"])[1], yaw=s["yaw"]) for s in yard["spots"]]
        scen = dict(yard=name, company=yard["company"], city=yard["city"], descriptor=yard["descriptor"], origin=[ox, oy],
                    grid=dict(file=os.path.basename(grid_file), nx=nx, ny=ny, res=RES, x0=x0, y0=y0),
                    gate=dict(x=g[0], y=g[1], yaw_in=yaw_in, why=why),
                    start=dict(x=rear_point[0], y=rear_point[1], th=yaw_in),
                    outlines=outlines, blocks=blocks, roads=roads, corridor=corridor, spots=spots)
        json.dump(scen, open(os.path.join(a.out, name + ".json"), "w", encoding="utf-8"))
        print(f"{name}: grid {nx}x{ny}, free {100 * free.mean():.0f} %, gate {why} at {g[0]:.1f},{g[1]:.1f} inward {math.degrees(yaw_in):.0f} deg, "
              f"{len(outlines)} outline(s), {len(blocks)} blocked polygons, {len(roads)} road lines")


if __name__ == "__main__":
    main()
