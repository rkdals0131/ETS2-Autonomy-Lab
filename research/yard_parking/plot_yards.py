"""Draw the extracted yards (yards/*.json): UI map points (lines and polygons by colour), control nodes
and the road joined there, company spots (arrow = spot yaw, box = a 13.6 m trailer whose rear end is
at the spot and whose nose points along the spot yaw, assumption A1 in README), descriptor spawn points and triggers.

    apps/learn/.venv-cuda/Scripts/python research/yard_parking/plot_yards.py [--out research/yard_parking/out/yards_raw.png]
"""
import argparse
import glob
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
COLORS = {"None": "#9aa3ad", "Light": "#d9c98c", "Dark": "#5b6570", "Green": "#8cc58c", "10": "#222222", "12": "#3a8a3a"}
SPOT = {"Easy": "#2a9d4b", "Medium": "#e09b1a", "Hard": "#c8343b", "None": "#777777"}


def trailer_box(x, y, yaw, front=13.6, rear=0.0, half=1.275):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(front, half), (front, -half), (-rear, -half), (-rear, half)]
    return [(x + a * c - b * s, y + a * s + b * c) for a, b in pts]


def draw(ax, yard):
    mp = yard["map_points"]
    for p in mp:
        for n in p["neighbors"]:
            if n < 0 or n >= len(mp) or n < p["index"]:
                continue
            q = mp[n]
            poly = p["road_size"] == "Polygon"
            ax.plot([p["position"][0], q["position"][0]], [p["position"][1], q["position"][1]],
                    color=COLORS.get(p["color"], "k") if poly else "#3060c0", lw=1.0 if poly else 2.5, zorder=2)
    for p in mp:
        ax.annotate(f'{p["index"]}{p["color"][0]}{"P" if p["road_size"]=="Polygon" else p["road_size"][:2]}', p["position"], fontsize=4, color="#555")
    for n in yard["nodes"]:
        x, y = n["position"]
        ax.plot(x, y, "ks", ms=4, zorder=5)
        ax.annotate(f'node{n["index"]} {n["joins"] or "-"}', (x, y), fontsize=5)
        ax.arrow(x, y, 6 * math.cos(n["yaw"]), 6 * math.sin(n["yaw"]), width=0.3, color="k", zorder=5)
        if n.get("road"):
            r = n["road"]
            ax.plot([p[0] for p in r], [p[1] for p in r], color="#3060c0", lw=6, alpha=.3)
    for s in yard["spots"]:
        x, y = s["position"]
        col = SPOT[s["difficulty"]] if s["depot"] == "Unload" else "#7b3fb3"
        ax.add_patch(Polygon(trailer_box(x, y, s["yaw"]), closed=True, fill=False, ec=col, lw=1.2, zorder=4))
        ax.arrow(x, y, 4 * math.cos(s["yaw"]), 4 * math.sin(s["yaw"]), width=0.25, color=col, zorder=6)
        ax.annotate(f'{s["index"]} {s["depot"][0]}{s["difficulty"][0]} {s["trailer_length_m"]}', (x, y), fontsize=5, color=col)
    for s in yard["ppd_spawn_points"]:
        ax.plot(*s["position"], "x", color="#444", ms=3)
    for t in yard["triggers"]:
        ax.plot(*t["position"], "^", color="#a050a0", ms=3)
    ax.plot(*yard["company_point"], "*", color="#c0a000", ms=8)
    ctx = yard.get("context", {})
    for r in ctx.get("roads", []):
        ax.plot([p[0] for p in r["points"]], [p[1] for p in r["points"]], color="#d06030", lw=1, alpha=.7, zorder=1)
    for c in ctx.get("curves", []):
        ax.plot([p[0] for p in c["points"]], [p[1] for p in c["points"]], color="#30a0d0", lw=.6, alpha=.7, zorder=1)
    xs = [p["position"][0] for p in mp]; ys = [p["position"][1] for p in mp]
    ax.set_xlim(min(xs) - 30, max(xs) + 30); ax.set_ylim(min(ys) - 30, max(ys) + 30)
    ax.set_aspect("equal")
    ax.set_title(f'{yard["company"]} {yard["city"]}\n{os.path.basename(yard["descriptor"])}', fontsize=7)
    ax.tick_params(labelsize=5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--yards", default=os.path.join(HERE, "yards"))
    ap.add_argument("--out", default=os.path.join(HERE, "out", "yards_raw.png"))
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(a.yards, "*.json")))
    cols = 3
    rows = math.ceil(len(files) / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(6 * cols, 6 * rows))
    for ax, f in zip(axes.flat, files):
        draw(ax, json.load(open(f, encoding="utf-8")))
    for ax in list(axes.flat)[len(files):]:
        ax.axis("off")
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    fig.savefig(a.out, dpi=130)
    print(a.out)


if __name__ == "__main__":
    main()
