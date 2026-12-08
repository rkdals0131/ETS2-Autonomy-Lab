"""Figures of mass_yard runs traced with --trace-dir (S40): the planning world's grid as the planner saw it,
the start, the goal, the plans and the closed loop.

    apps/learn/.venv-cuda/Scripts/python research/yard_parking/mass_plot.py --traces <dir> --cases <id>[,<id>...] --out x.png [--cols 2]

Grey: blocked cells (outside the outline or corridor, obstacle polygons, job trailers on Load spots).
Purple boxes: the coupling target trailer. Black triangle and outline: the start; dashed box and circle:
the goal (13.6 m trailer, judged radius). Blue dots: plan forward, red: reverse (tractor reference
point); black line: the tractor's path, brown: the trailer axle's; thin grey outlines every 8 s, thick
black the last pose.
"""
import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def box(x, y, th, ahead, behind, half):
    c, s = math.cos(th), math.sin(th)
    pts = [(ahead, half), (ahead, -half), (-behind, -half), (-behind, half), (ahead, half)]
    return [x + a * c - b * s for a, b in pts], [y + a * s + b * c for a, b in pts]


def rig(ax, x, y, th, beta, R, trailer, **kw):
    ax.plot(*box(x, y, th, R["front_m"], R["rear_m"], R["half_width_m"]), **kw)
    if trailer:
        kx, ky = x - R["hitch_offset_m"] * math.cos(th), y - R["hitch_offset_m"] * math.sin(th)
        ax.plot(*box(kx, ky, th - beta, R["trailer_front_m"], R["trailer_rear_m"], R["trailer_half_width_m"]), **kw)


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def draw(ax, d, cid, title=None):
    meta = json.load(open(os.path.join(d, cid + "__meta.json"), encoding="utf-8"))
    g = meta["grid"]
    grid = np.fromfile(os.path.join(d, cid + "__grid.bin"), np.uint8).reshape(g["ny"], g["nx"])
    run = read_csv(os.path.join(d, cid + "__run.csv"))
    plans = read_csv(os.path.join(d, cid + "__plans.csv"))
    R, trailer = meta["rig"], meta["trailer"]
    sx, sy, sth = meta["start"]
    gx, gy, gth = meta["goal"]
    xs = [sx, gx] + [r["x"] for r in run] + [p["x"] for p in plans]
    ys = [sy, gy] + [r["y"] for r in run] + [p["y"] for p in plans]
    pad = 25
    x0, x1, y0, y1 = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    i0, i1 = max(0, int((x0 - g["x0"]) / g["res"])), min(g["nx"], int((x1 - g["x0"]) / g["res"]) + 1)
    j0, j1 = max(0, int((y0 - g["y0"]) / g["res"])), min(g["ny"], int((y1 - g["y0"]) / g["res"]) + 1)
    sub = grid[j0:j1, i0:i1]
    step = max(1, int(max(sub.shape) / 900))
    sub = sub[::step, ::step]
    ax.imshow(sub, cmap="Greys", vmin=0, vmax=2.2, origin="lower", interpolation="nearest",
              extent=[g["x0"] + i0 * g["res"], g["x0"] + i1 * g["res"], g["y0"] + j0 * g["res"], g["y0"] + j1 * g["res"]])
    for k in ("low", "nose"):
        if k in meta:
            ax.plot(*box(*meta[k]), color="purple", lw=1)
    # Goal.
    if trailer:
        prb = R["park_ref_behind_kingpin_m"]
        # the goal is the trailer's parking reference point; draw the 13.6 m trailer box ahead of it
        kx, ky = gx + prb * math.cos(gth), gy + prb * math.sin(gth)
        ax.plot(*box(kx, ky, gth, R["trailer_front_m"], R["trailer_rear_m"], R["trailer_half_width_m"]), "k--", lw=.8)
        ax.add_patch(plt.Circle((gx, gy), 1.2, fill=False, color="green", lw=1))
    else:
        ax.plot([gx], [gy], "g+", ms=10)
    rig(ax, sx, sy, sth, 0, R, trailer, color="k", lw=.6)
    ax.plot([sx], [sy], "k^", ms=6)
    if plans:
        P = np.array([[p["x"], p["y"], p["dir"]] for p in plans])
        ax.scatter(P[:, 0], P[:, 1], s=1, c=np.where(P[:, 2] > 0, "tab:blue", "tab:red"))
    if run:
        ax.plot([r["x"] for r in run], [r["y"] for r in run], "k-", lw=.8)
        if trailer:
            ax.plot([r["ax"] for r in run], [r["ay"] for r in run], color="saddlebrown", lw=.8)
        last_t = -1e9
        for r in run:
            if r["t"] - last_t >= 8:
                rig(ax, r["x"], r["y"], r["th"], r["beta"], R, trailer, color="0.55", lw=.4)
                last_t = r["t"]
        r = run[-1]
        rig(ax, r["x"], r["y"], r["th"], r["beta"], R, trailer, color="k", lw=1.2)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.tick_params(labelsize=6)
    ax.set_title(title or cid, fontsize=7)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--traces", required=True)
    ap.add_argument("--cases", required=True, help="comma-separated case ids; id=title to set a title")
    ap.add_argument("--out", required=True)
    ap.add_argument("--cols", type=int, default=2)
    ap.add_argument("--size", type=float, default=4.0)
    a = ap.parse_args(argv)
    items = [c.split("=", 1) if "=" in c else (c, None) for c in a.cases.split(";")] if ";" in a.cases else \
            [c.split("=", 1) if "=" in c else (c, None) for c in a.cases.split(",")]
    n = len(items)
    cols = min(a.cols, n)
    rows = math.ceil(n / cols)
    fig, axs = plt.subplots(rows, cols, figsize=(a.size * cols, a.size * rows), squeeze=False)
    for k, (cid, title) in enumerate(items):
        draw(axs[k // cols][k % cols], a.traces, cid, title)
    for k in range(n, rows * cols):
        axs[k // cols][k % cols].axis("off")
    fig.tight_layout()
    fig.savefig(a.out, dpi=90)
    print(a.out)


if __name__ == "__main__":
    main()
