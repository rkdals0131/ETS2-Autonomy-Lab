"""Pictures of a city simulator episode (sim_city's <out> folder): a PNG frame every --every seconds
centred on the ego, an overview of the whole run on the map strip and a speed/stop timeline.

    apps/learn/.venv-cuda/Scripts/python apps/sim/python/city_render.py apps/sim/out/<episode> --graph <C1 lane graph>

Inputs: <episode>/episode.jsonl (sim_city's log: ego pose, AI boxes, lights, the planner's stop),
decisions.jsonl, metrics.json, and the lane graph for the lanes. Writes <episode>/frames/NNNN.png,
overview.png and timeline.png. Needs numpy and matplotlib (apps/learn/.venv-cuda has them).

Colours: lights green, amber, red (red-amber orange); AI cars grey, held at a red light dark red,
giving way orange; the ego tractor blue, its trailer light blue.
"""
import argparse
import json
import math
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection, PolyCollection  # noqa: E402

LIGHT = {8: "#2ca02c", 1: "#ffbf00", 2: "#d62728", 4: "#ff7f0e", 3: "#7f7f7f"}
STOP = {0: "", 1: "traffic light", 2: "barrier", 3: "destination", 4: "junction yield", 5: "stop sign"}
CAUSE_COLOR = {"traffic light": "#d62728", "junction yield": "#ff7f0e", "stop sign": "#9467bd", "destination": "#2ca02c",
               "vehicle ahead": "#7f7f7f", "barrier": "#8c564b", "lane end": "#17becf", "other": "#bcbd22"}
# The ego (sim.hpp EgoGeometry, city_sim.cpp).
FRONT, REAR_OVERHANG, WIDTH = 5.2, 1.0, 2.5
HITCH, TRAILER_FRONT, TRAILER_LENGTH, TRAILER_WIDTH = .478, 1.2, 13.6, 2.55


def box(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(length / 2, width / 2), (-length / 2, width / 2), (-length / 2, -width / 2), (length / 2, -width / 2)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def ego_boxes(x, y, yaw, hitch):
    c, s = math.cos(yaw), math.sin(yaw)
    mid = (FRONT - REAR_OVERHANG) / 2
    tractor = box(x + mid * c, y + mid * s, yaw, FRONT + REAR_OVERHANG, WIDTH)
    ty = yaw - hitch
    kx, ky = x - HITCH * c, y - HITCH * s
    back = TRAILER_LENGTH / 2 - TRAILER_FRONT
    trailer = box(kx - back * math.cos(ty), ky - back * math.sin(ty), ty, TRAILER_LENGTH, TRAILER_WIDTH)
    return tractor, trailer


def load(folder):
    records = [json.loads(line) for line in (folder / "episode.jsonl").open(encoding="utf-8")]
    decisions = [json.loads(line) for line in (folder / "decisions.jsonl").open(encoding="utf-8")] if (folder / "decisions.jsonl").exists() else []
    metrics = json.loads((folder / "metrics.json").read_text(encoding="utf-8")) if (folder / "metrics.json").exists() else {}
    return records, decisions, metrics


def decision_at(decisions, t):
    text = ""
    for d in decisions:
        if "decision" not in d:
            continue
        if d["t"] > t + 1e-6:
            break
        text = d["decision"]
    return text


def lane_lines(graph):
    roads, junctions = [], []
    for lane in graph["lanes"]:
        pts = [(p[0], p[1]) for p in lane["points"]]
        (junctions if lane["kind"] == "junction" else roads).append(pts)
    return roads, junctions


def wrap(text, width=110):
    out, line = [], ""
    for part in text.split("; "):
        if len(line) + len(part) + 2 > width and line:
            out.append(line)
            line = part
        else:
            line = part if not line else line + "; " + part
    if line:
        out.append(line)
    return "\n".join(out)


def frames(folder, records, decisions, roads, junctions, every, half):
    out = folder / "frames"
    out.mkdir(exist_ok=True)
    for old in out.glob("*.png"):
        old.unlink()
    next_t, k = 0.0, 0
    fig, ax = plt.subplots(figsize=(8, 8.6), dpi=100)
    for r in records:
        if r["t"] + 1e-6 < next_t:
            continue
        next_t += every
        x, y, yaw, v, a, hitch = r["ego"]
        ax.clear()
        ax.set_xlim(x - half, x + half)
        ax.set_ylim(y - half, y + half)
        ax.set_aspect("equal")
        ax.set_facecolor("#fafafa")
        ax.add_collection(LineCollection(roads, colors="#b0b0b0", linewidths=1.0, zorder=1))
        ax.add_collection(LineCollection(junctions, colors="#d8d8d8", linewidths=.8, zorder=1))
        cars, colors = [], []
        for vid, cx, cy, cyaw, length, width, cv, wait, *_ in r["ai"]:
            if abs(cx - x) > half + 20 or abs(cy - y) > half + 20:
                continue
            cars.append(box(cx, cy, cyaw, length, width))
            colors.append("#8b0000" if wait == 1 else "#ff7f0e" if wait == 2 else "#6f6f6f")
        if cars:
            ax.add_collection(PolyCollection(cars, facecolors=colors, edgecolors="black", linewidths=.4, zorder=3))
        tractor, trailer = ego_boxes(x, y, yaw, hitch)
        ax.add_collection(PolyCollection([trailer, tractor], facecolors=["#9ecae1", "#1f77b4"], edgecolors="black", linewidths=.6, zorder=4))
        for lx, ly, state in r["lights"]:
            ax.scatter([lx], [ly], s=36, c=LIGHT.get(state, "#7f7f7f"), edgecolors="black", linewidths=.5, zorder=5)
        reason, dist = r["stop"]
        stop = f"stop: {STOP.get(reason, reason)} in {dist:.1f} m" if reason else "stop: none"
        lead = r.get("lead")
        lead_text = "" if not lead else ("lead: stop point" if lead[0] == -1 else "lead: lane end" if lead[0] == -2 else f"lead: car {lead[0]}") + f" {lead[1]:.1f} m"
        ax.set_title(f"t {r['t']:6.1f} s   {v * 3.6:5.1f} km/h   a {a:+.2f} m/s²   {stop}   {lead_text}", fontsize=9, loc="left")
        ax.text(.01, .01, wrap(decision_at(decisions, r["t"])), transform=ax.transAxes, fontsize=7.5, va="bottom",
                bbox=dict(facecolor="white", alpha=.8, edgecolor="none"))
        ax.tick_params(labelsize=7)
        fig.tight_layout()
        fig.savefig(out / f"{k:04d}.png")
        k += 1
    plt.close(fig)
    return k


def overview(folder, records, metrics, roads, junctions):
    xs = [r["ego"][0] for r in records]
    ys = [r["ego"][1] for r in records]
    vs = [r["ego"][3] * 3.6 for r in records]
    fig, ax = plt.subplots(figsize=(11, 8), dpi=110)
    ax.add_collection(LineCollection(roads, colors="#c8c8c8", linewidths=.8))
    ax.add_collection(LineCollection(junctions, colors="#e0e0e0", linewidths=.6))
    sc = ax.scatter(xs, ys, c=vs, s=4, cmap="viridis", vmin=0, vmax=max(55, max(vs) if vs else 55), zorder=3)
    fig.colorbar(sc, ax=ax, label="speed (km/h)", shrink=.7)
    for s in metrics.get("stop_list", []):
        color = CAUSE_COLOR.get(s["cause"], "black")
        ax.scatter([s["x"]], [s["y"]], s=70, marker="X", c=color, edgecolors="black", zorder=4)
        ax.annotate(f"{s['t']:.0f} s {s['cause']} {s['duration_s']:.0f} s", (s["x"], s["y"]), fontsize=7, xytext=(5, 5), textcoords="offset points")
    pad = 80
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.set_aspect("equal")
    ax.set_title(f"{folder.name}: {metrics.get('end_reason', '?')} after {metrics.get('sim_s', 0):.0f} s, {metrics.get('distance_m', 0):.0f} m, "
                 f"{metrics.get('stops', 0)} stops, {metrics.get('collisions', 0)} collisions", fontsize=10)
    fig.tight_layout()
    fig.savefig(folder / "overview.png", bbox_inches="tight")
    plt.close(fig)


def timeline(folder, records, metrics):
    t = [r["t"] for r in records]
    v = [r["ego"][3] * 3.6 for r in records]
    reason = [r["stop"][0] for r in records]
    fig, ax = plt.subplots(figsize=(12, 4), dpi=110)
    ax.plot(t, v, color="#1f77b4", lw=1.2, label="ego speed")
    for code, name in STOP.items():
        if not code:
            continue
        mask = [r == code for r in reason]
        if any(mask):
            ax.fill_between(t, 0, 60, where=mask, color=CAUSE_COLOR.get(name, "grey"), alpha=.15, step="mid", label=f"planner stop: {name}")
    for s in metrics.get("stop_list", []):
        ax.axvspan(s["t"], s["t"] + s["duration_s"], ymin=0, ymax=.05, color=CAUSE_COLOR.get(s["cause"], "black"))
    ax.set_xlabel("t (s)")
    ax.set_ylabel("km/h")
    ax.set_ylim(0, 60)
    ax.legend(fontsize=7, loc="upper right")
    ax.grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(folder / "timeline.png")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("episode", help="sim_city's --out folder")
    parser.add_argument("--graph", required=True, help="the lane graph file the episode ran on")
    parser.add_argument("--every", type=float, default=1.0, help="seconds between frames (0: no frames)")
    parser.add_argument("--half", type=float, default=70, help="half the frame's width, m")
    args = parser.parse_args()
    folder = pathlib.Path(args.episode)
    records, decisions, metrics = load(folder)
    graph = json.loads(pathlib.Path(args.graph).read_text(encoding="utf-8"))
    roads, junctions = lane_lines(graph)
    overview(folder, records, metrics, roads, junctions)
    timeline(folder, records, metrics)
    n = frames(folder, records, decisions, roads, junctions, args.every, args.half) if args.every > 0 else 0
    print(f"{folder}: overview.png, timeline.png, {n} frames")


if __name__ == "__main__":
    main()
