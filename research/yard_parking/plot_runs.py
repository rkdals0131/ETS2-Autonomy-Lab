"""Draw yard_sim runs: the yard raster (grey = blocked), trailers assumed on the load spots, the target
spot, the first plan (tractor rear point and trailer axle) and the executed rig every few seconds.

    apps/learn/.venv-cuda/Scripts/python research/yard_parking/plot_runs.py --traces out/traces --out fig.png [--match park_4__nominal,...]
"""
import argparse
import glob
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
L1, M1, L2 = 3.158, .478, 7.851
FRONT, REAR, HALF = 4.658, 2.0, 1.25
KP_FRONT, KP_REAR, T_HALF = 1.73, 11.87, 1.275
SPOT = {"Easy": "#2a9d4b", "Medium": "#e09b1a", "Hard": "#c8343b"}


def rect(x, y, th, ahead, behind, half):
    c, s = math.cos(th), math.sin(th)
    return [(x + a * c - b * s, y + a * s + b * c) for a, b in ((ahead, half), (ahead, -half), (-behind, -half), (-behind, half))]


def rig(ax, x, y, th, beta, col, lw=.6, trailer=True, alpha=1):
    ax.add_patch(Polygon(rect(x, y, th, FRONT, REAR, HALF), closed=True, fill=False, ec=col, lw=lw, alpha=alpha))
    if trailer:
        hx, hy, t2 = x - M1 * math.cos(th), y - M1 * math.sin(th), th - beta
        ax.add_patch(Polygon(rect(hx, hy, t2, KP_FRONT, KP_REAR, T_HALF), closed=True, fill=False, ec=col, lw=lw, alpha=alpha))


def draw(ax, scen_file, base, title=None):
    scen = json.load(open(scen_file, encoding="utf-8"))
    g = scen["grid"]
    grid = np.fromfile(os.path.join(os.path.dirname(scen_file), g["file"]), dtype=np.uint8).reshape(g["ny"], g["nx"])
    ext = [g["x0"], g["x0"] + g["nx"] * g["res"], g["y0"], g["y0"] + g["ny"] * g["res"]]
    ax.imshow(grid, origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=2.2, interpolation="nearest")
    parts = os.path.basename(base).split("__")
    mode, spot = parts[1].split("_")[0], int(parts[1].split("_")[1])
    for s in scen["spots"]:
        if s["depot"] == "Load" and s["index"] != spot:
            ax.add_patch(Polygon(rect(s["x"], s["y"], s["yaw"], 13.6, 0, 1.275), closed=True, fc="#9a86c0", ec="none", alpha=.8))
        if s["index"] == spot:
            col = SPOT.get(s["difficulty"], "#7b3fb3") if s["depot"] == "Unload" else "#7b3fb3"
            ax.add_patch(Polygon(rect(s["x"], s["y"], s["yaw"], 13.6, 0, 1.275), closed=True, fill=False, ec=col, lw=1.5, ls="--"))
            ax.add_patch(plt.Circle((s["x"], s["y"]), 1.2, fill=False, ec=col, lw=.8))
            ax.annotate("", (s["x"] + 4 * math.cos(s["yaw"]), s["y"] + 4 * math.sin(s["yaw"])), (s["x"], s["y"]), arrowprops=dict(arrowstyle="->", color=col))
    trailer = mode == "park"
    pf = base + "__plans.csv"
    if os.path.exists(pf):
        P = np.atleast_1d(np.genfromtxt(pf, delimiter=",", names=True))
        if P.size:
            first = P[P["plan"] == 0]
            for d, col in ((1, "#2060d0"), (-1, "#d03030")):
                m = first["dir"] == d
                ax.plot(first["x"][m], first["y"][m], ".", ms=.6, color=col)
                if trailer:
                    ax.plot(first["ax"][m], first["ay"][m], ".", ms=.6, color=col, alpha=.4)
    rf = base + "__run.csv"
    if os.path.exists(rf):
        R = np.atleast_1d(np.genfromtxt(rf, delimiter=",", names=True))
        ax.plot(R["x"], R["y"], "-", color="#203040", lw=.6)
        if trailer:
            ax.plot(R["ax"], R["ay"], "-", color="#806020", lw=.6)
        t_last = -1e9
        for r in R:
            if r["t"] - t_last >= 6:
                rig(ax, r["x"], r["y"], r["th"], r["beta"], "#304050", lw=.4, trailer=trailer, alpha=.6)
                t_last = r["t"]
        r = R[-1]
        rig(ax, r["x"], r["y"], r["th"], r["beta"], "#000000", lw=1.0, trailer=trailer)
    st = scen["start"]
    ax.plot(st["x"], st["y"], "k^", ms=5)
    ax.set_aspect("equal")
    ax.set_xlim(ext[0], ext[1]); ax.set_ylim(ext[2], ext[3])
    ax.set_title(title or os.path.basename(base), fontsize=7)
    ax.tick_params(labelsize=5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--traces", default=os.path.join(HERE, "out", "traces"))
    ap.add_argument("--scen", default=os.path.join(HERE, "out", "scen"))
    ap.add_argument("--match", default="")
    ap.add_argument("--cols", type=int, default=3)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    bases = sorted({f[:-len("__run.csv")] for f in glob.glob(os.path.join(a.traces, "*__run.csv"))})
    if a.match:
        keys = a.match.split(",")
        bases = [b for b in bases if any(k in os.path.basename(b) for k in keys)]
    if not bases:
        raise SystemExit("no traces")
    rows = math.ceil(len(bases) / a.cols)
    fig, axes = plt.subplots(rows, a.cols, figsize=(5.5 * a.cols, 5.5 * rows), squeeze=False)
    for ax, b in zip(axes.flat, bases):
        yard = os.path.basename(b).split("__")[0]
        draw(ax, os.path.join(a.scen, yard + ".json"), b)
    for ax in list(axes.flat)[len(bases):]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print(a.out)


if __name__ == "__main__":
    main()
