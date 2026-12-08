"""Pictures of C10 grids for checking by eye: one PNG per chosen sample.

    .venv-cuda/Scripts/python -m bev.render runs/bev/game/20261207-021022-6a40681f --clock 02:18:25 02:18:31 --every 1
    .venv-cuda/Scripts/python -m bev.render runs/bev/game/20261207-030828-b303b1c8 --clock 03:34:57

Picks the samples whose local clock time (the sample's "clock") is nearest to each --clock, or
every --every seconds between two given times. Writes <out>/<recording>_<clock>.png (default out:
runs/bev/figures). Three panels, the ego's x forward drawn upwards and y left to the left:
  1 map and stops: drivable, route, junction, lane centres, road edges, stop lines (must red, go
    green), static obstacles, the ego tractor and trailer, objects now by class
  2 objects at t - 1.0, t - 0.5 and t (lighter = older) with velocity arrows from the vx, vy channels
  3 future occupancy (target 'all' channel, colour = time 0.5-6 s), cells with known = 0 hatched in
    black, the ego's recorded future path
"""
import argparse
import datetime
import json
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from bev import grid as G  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
DEFAULT_OUT = HERE.parent / "runs" / "bev" / "figures"
EXTENT = (G.Y_MAX, G.Y_MIN, G.X_MIN, G.X_MAX)     # imshow extent: left = +y (left), bottom = x min

MAP_LAYERS = (            # channel, RGB
    (0, (0.86, 0.86, 0.86)), (1, (0.70, 0.82, 0.95)), (2, (0.98, 0.90, 0.62)), (3, (0.55, 0.55, 0.55)),
    (4, (0.10, 0.10, 0.10)), (7, (0.55, 0.35, 0.20)),
    (8, (0.15, 0.40, 0.85)), (9, (0.50, 0.20, 0.65)), (10, (0.90, 0.50, 0.10)), (11, (0.40, 0.40, 0.40)),
    (27, (0.35, 0.45, 0.15)), (26, (0.10, 0.30, 0.10)), (5, (0.90, 0.10, 0.10)), (6, (0.10, 0.70, 0.20)),
)


def image(planes, layers):
    """RGB [320, 160, 3] (row 0 = x max) from 0/1 planes painted in order."""
    rgb = np.ones((G.ROWS, G.COLS, 3))
    for c, colour in layers:
        rgb[planes[c] > 0.5] = colour
    return rgb[::-1, ::-1]


def to_img(a):
    return a[::-1, ::-1]


def clock_seconds(text):
    h, m, s = text.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)


def draw(sample, inputs, target, known, title, path):
    fig, axes = plt.subplots(1, 3, figsize=(18, 11), sharey=True)
    for ax in axes:
        ax.set_xlim(G.Y_MAX, G.Y_MIN)
        ax.set_ylim(G.X_MIN, G.X_MAX)
        ax.set_aspect("equal")
        ax.set_xlabel("y (m, left +)")
    axes[0].set_ylabel("x (m, forward)")
    axes[0].imshow(image(inputs, MAP_LAYERS), extent=EXTENT, interpolation="nearest")
    axes[0].set_title("map, stops (red must, green go), objects now, ego")

    rgb = np.ones((G.ROWS, G.COLS, 3))
    for k, shade in ((2, 0.80), (1, 0.55), (0, 0.15)):
        occ = inputs[8 + 6 * k:12 + 6 * k].any(0)
        rgb[occ] = (shade, shade, min(1.0, shade + 0.4))
    rgb[inputs[26] > 0.5] = (0.1, 0.3, 0.1)
    rgb[inputs[27] > 0.5] = (0.35, 0.45, 0.15)
    axes[1].imshow(to_img(rgb), extent=EXTENT, interpolation="nearest")
    vx, vy = inputs[12], inputs[13]
    ii, jj = np.nonzero((np.abs(vx) + np.abs(vy)) > 1e-3)
    if len(ii):
        pick = slice(None, None, max(1, len(ii) // 400))
        xc, yc = G.XC[ii[pick]], G.YC[jj[pick]]
        axes[1].quiver(yc, xc, vy[ii, jj][pick] * G.SPEED_SCALE, vx[ii, jj][pick] * G.SPEED_SCALE,
                       angles="xy", scale_units="xy", scale=1.0, width=0.002, color="crimson")
    axes[1].set_title("objects t-1.0 / t-0.5 / t, velocity (1 s of travel)")

    if target is not None:
        when = np.full((G.ROWS, G.COLS), np.nan)
        for k in range(len(target) - 1, -1, -1):
            when[target[k, 0] > 0.5] = G.FUTURE_STEP_S * (k + 1)
        axes[2].imshow(to_img(inputs[0] > 0.5) * 0.15, extent=EXTENT, cmap="Greys", vmin=0, vmax=1, interpolation="nearest")
        im = axes[2].imshow(to_img(when), extent=EXTENT, cmap="viridis", vmin=0.5, vmax=6.0, interpolation="nearest")
        unknown = (known < 0.5).any(0)
        if unknown.any():
            axes[2].contourf(G.YC, G.XC, unknown.astype(float), levels=[0.5, 1.5], colors="none", hatches=["////"])
        fig.colorbar(im, cax=axes[2].inset_axes([0.88, 0.55, 0.03, 0.4]), label="future time (s)")
    fut = np.asarray([r[1:3] for r in sample.get("future") or []], float).reshape(-1, 2)
    if len(fut):
        axes[2].plot(fut[:, 1], fut[:, 0], color="black", lw=1.5, label="ego future (8 s)")
        axes[2].legend(loc="lower right")
    axes[2].set_title("future occupancy (all), known = 0 hatched")
    fig.suptitle(title)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def describe(sample, recording):
    ego = sample.get("ego") or {}
    stop = sample.get("stop") or {}
    sems = [f"k{r[3]} s{r[4]} ({r[0]:.1f}, {r[1]:.1f})" for r in sample.get("semaphores") or [] if abs(r[0]) < 60 and abs(r[1]) < 30]
    return (f"{recording}  {sample.get('clock')}  v {ego.get('v', 0) * 3.6:.0f} km/h  stop {stop.get('reason')} "
            f"{stop.get('distance_m')} m  lights {sample.get('lights')}\nsemaphores near: {', '.join(sems[:6]) or 'none'}\n"
            f"decision: {(sample.get('decision') or '')[:150]}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", help="a converted recording folder (samples.jsonl)")
    ap.add_argument("--clock", nargs="+", required=True, help="HH:MM:SS[.s] local times; two with --every for a range")
    ap.add_argument("--every", type=float, default=0.0)
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    args = ap.parse_args(argv)
    folder = pathlib.Path(args.folder)
    samples = [json.loads(x) for x in (folder / "samples.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    times = np.array([clock_seconds(s["clock"]) if s.get("clock") else np.nan for s in samples])
    wanted = [clock_seconds(c) for c in args.clock]
    if args.every > 0 and len(wanted) == 2:
        wanted = list(np.arange(wanted[0], wanted[1] + 1e-6, args.every))
    done = set()
    for w in wanted:
        k = int(np.nanargmin(np.abs(times - w)))
        if k in done:
            continue
        done.add(k)
        s = samples[k]
        inputs, _ = G.rasterize(s)
        target, known = G.rasterize_target(s) if "objects_future" in s else (None, None)
        name = f"{folder.name}_{s['clock'].replace(':', '').replace('.', '_')}.png"
        draw(s, inputs, target, known, describe(s, folder.name), pathlib.Path(args.out) / name)
        print("wrote", pathlib.Path(args.out) / name, f"(wanted {datetime.timedelta(seconds=w)}, got {s['clock']})")


if __name__ == "__main__":
    main()
