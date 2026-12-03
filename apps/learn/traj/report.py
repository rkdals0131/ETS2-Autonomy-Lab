"""The stage B report of a run: report/results.md (tables), results.json and PNG figures.

Rows: the baselines (cv_straight, route_cv), then every trained entry in name order. Figures
(colors: the reference categorical palette in its fixed order, one slot per row, validated for
lines and bars on white with scripts/validate_palette.js; the tables are the text view):
  displacement_vs_time.png   mean displacement at every output time (the FDE curve)
  situations_fde.png         FDE at the last time per situation
  examples.png               six test scenes: route, objects, the target and the predictions
"""
import json
import math
import pathlib

import numpy as np

from . import metrics as MX
from . import scene as S
from .train import open_run, read_json, write_json

SERIES = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
MARKERS = ("o", "s", "^", "D", "v", "P", "X", "h")
INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"


def fmt(v, digits=2):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "-"
    if isinstance(v, float):
        return f"{v:.{digits}f}"
    return str(v)


def rows_of(run):
    run = pathlib.Path(run)
    rows = []
    for name in ("cv_straight", "route_cv"):
        ev = read_json(run / "baselines" / name / "eval.json")
        if ev:
            rows.append({"name": name, "kind": "baseline", "eval": ev})
    root = run / "entries"
    for p in sorted(root.iterdir()) if root.exists() else []:
        ev = read_json(p / "eval.json")
        if ev:
            rows.append({"name": p.name, "kind": "model", "eval": ev, "train": read_json(p / "train.json", {}),
                         "latency": read_json(p / "latency.json")})
    return rows


def tables(rows, info, split, grid):
    hs = MX.HORIZONS
    lines = ["## Errors on the test split (m; most likely mode)", "",
             "| row | params | trained on, s | epochs (best) | ADE | " + " | ".join(f"ADE@{h:g}" for h in hs) + " | "
             + " | ".join(f"FDE@{h:g}" for h in hs) + " | lat | lon | lat end | lon end | v MAE m/s | yaw MAE deg | minADE / minFDE (K) | ONNX median / p99 ms | parity |",
             "|" + "---|" * (14 + 2 * len(hs))]
    for r in rows:
        a = r["eval"]["all"]
        t = r.get("train") or {}
        lat = r.get("latency") or {}
        trained = f"{t.get('device', '-')}{'*' if t.get('fallback') else ''} {fmt(t.get('wall_s'), 0)}" if t else "-"
        epochs = f"{t.get('epochs_run')} ({t.get('best_epoch')})" if t else "-"
        mk = r["eval"].get("min_of_k")
        mink = f"{fmt(mk['min_ade'])} / {fmt(mk['min_fde_end'])} ({mk['k']})" if mk else "-"
        ms = f"{lat['median_us'] / 1000:.2f} / {lat['p99_us'] / 1000:.2f}" if lat else "-"
        par = ("PASS" if lat["parity"]["ok"] else "FAIL") if lat else "-"
        lines.append(f"| {r['name']} | {t.get('params', '-')} | {trained} | {epochs} | {fmt(a['ade'])} | "
                     + " | ".join(fmt(a[f'ade_{h:g}']) for h in hs) + " | " + " | ".join(fmt(a[f'fde_{h:g}']) for h in hs)
                     + f" | {fmt(a['lat'])} | {fmt(a['lon'])} | {fmt(a['lat_end'])} | {fmt(a['lon_end'])} | {fmt(a['v_mae'])} | "
                     f"{fmt(a['yaw_mae_deg'])} | {mink} | {ms} | {par} |")
    end = f"{grid.horizon:g}"
    lines += ["", f"## By situation: ADE / FDE@{end} (m), samples in brackets", "",
              "| row | all | " + " | ".join(S.SITUATIONS) + " |", "|" + "---|" * (2 + len(S.SITUATIONS))]
    for r in rows:
        ev = r["eval"]
        cells = [f"{fmt(ev['all']['ade'])} / {fmt(ev['all'][f'fde_{MX.HORIZONS[-1]:g}'])} ({ev['all']['n']})"]
        for s in S.SITUATIONS:
            x = ev["situations"][s]
            cells.append(f"{fmt(x['ade'])} / {fmt(x[f'fde_{MX.HORIZONS[-1]:g}'])} ({x['n']})" if x["n"] else "- (0)")
        lines.append(f"| {r['name']} | " + " | ".join(cells) + " |")
    lines += ["", f"## Stop compliance (a stop in force within {MX.STOP_RANGE_M:g} m; crossing = progress past the line by more than "
              f"{MX.STOP_TOLERANCE_M:g} m)", "",
              "| row | n | target crosses | prediction crosses | violations (prediction crosses, target holds) | overshoot m | "
              + " | ".join(f"{k}: n, violations" for k in S.STOP_REASONS[1:]) + " |", "|" + "---|" * (6 + len(S.STOP_REASONS) - 1)]
    for r in rows:
        st = r["eval"]["stop"]
        by = " | ".join(f"{b['n']}, {fmt(b['violation'], 3)}" for b in st["by_reason"].values())
        lines.append(f"| {r['name']} | {st['n']} | {fmt(st['target_cross'], 3)} | {fmt(st['pred_cross'], 3)} | "
                     f"{fmt(st['violation'], 3)} ({st['violations']}) | {fmt(st['overshoot_m'])} | {by} |")
    return "\n".join(lines)


def _style(ax, xlabel, ylabel, title):
    ax.set_xlabel(xlabel, color=INK2)
    ax.set_ylabel(ylabel, color=INK2)
    ax.set_title(title, color=INK, fontsize=10, loc="left")
    ax.grid(True, color=GRID, linewidth=1)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8)


def figures(run, rows, grid, split, arrays):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = pathlib.Path(run) / "report"
    plt.rcParams.update({"font.size": 9, "axes.facecolor": "white", "figure.facecolor": "white"})
    made = []

    fig, ax = plt.subplots(figsize=(6.5, 4))
    t = grid.times
    ends = []
    for i, r in enumerate(rows):
        c = np.asarray(r["eval"]["curve"], dtype=float)
        ax.plot(t, c, color=SERIES[i % 8], marker=MARKERS[i % 8], markersize=5 if len(t) <= 20 else 0, linewidth=2,
                markeredgecolor="white", markeredgewidth=1, label=r["name"])
        if len(c) and np.isfinite(c[-1]):
            ends.append([float(c[-1]), r["name"]])
    # Direct labels at the line ends, pushed apart to at least 4 % of the axis height.
    ends.sort()
    gap = 0.04 * max([e[0] for e in ends] + [1.0])
    for k in range(1, len(ends)):
        ends[k][0] = max(ends[k][0], ends[k - 1][0] + gap)
    for y, name in ends:
        ax.annotate(name, (t[-1], y), xytext=(6, 0), textcoords="offset points", va="center", fontsize=8, color=INK2)
    _style(ax, "time ahead, s", "mean displacement, m", "Displacement from the stack's trajectory (test split)")
    ax.set_xlim(0, t[-1] * 1.25)
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    fig.tight_layout()
    fig.savefig(out / "displacement_vs_time.png", dpi=130)
    plt.close(fig)
    made.append("displacement_vs_time.png")

    key = f"fde_{MX.HORIZONS[-1]:g}"
    cats = ["all"] + list(S.SITUATIONS)
    fig, ax = plt.subplots(figsize=(9, 4))
    width = 0.8 / max(1, len(rows))
    for i, r in enumerate(rows):
        ev = r["eval"]
        vals = [ev["all"][key]] + [ev["situations"][s][key] if ev["situations"][s]["n"] else np.nan for s in S.SITUATIONS]
        x = np.arange(len(cats)) + (i - (len(rows) - 1) / 2) * width
        ax.bar(x, vals, width=width * 0.92, color=SERIES[i % 8], label=r["name"], edgecolor="white", linewidth=1)
    n = [rows[0]["eval"]["all"]["n"]] + [rows[0]["eval"]["situations"][s]["n"] for s in S.SITUATIONS] if rows else [0] * len(cats)
    ax.set_xticks(np.arange(len(cats)), [f"{c}\n(n={k})" for c, k in zip(cats, n)])
    _style(ax, "", f"FDE at {grid.horizon:g} s, m", f"Final displacement per situation (test split); n = 0 shows no bar")
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "situations_fde.png", dpi=130)
    plt.close(fig)
    made.append("situations_fde.png")

    test_idx = S.indices(arrays, split["test"])
    if len(test_idx):
        preds = {}
        for r in rows:
            base = pathlib.Path(run) / ("baselines" if r["kind"] == "baseline" else "entries") / r["name"] / "pred_test.npz"
            if base.exists():
                d = np.load(base)
                preds[r["name"]] = MX.best_mode(d["traj"], d["logits"])
        sit = np.asarray(arrays["situation"][test_idx])
        rng = np.random.default_rng(0)
        picks = []
        for s in ("light_stop", "following", "junction_turn", "yield_wait", "free", "lane_change"):
            cand = np.flatnonzero(sit[:, S.SITUATIONS.index(s)])
            if len(cand):
                picks.append((s, int(rng.choice(cand))))
        rest = [k for k in rng.permutation(len(test_idx)).tolist() if k not in {p for _, p in picks}]
        picks += [("random", k) for k in rest[:max(0, 6 - len(picks))]]
        fig, axes = plt.subplots(2, 3, figsize=(12, 8))
        for ax, (s, k) in zip(axes.ravel(), picks[:6]):
            i = test_idx[k]
            route = np.asarray(arrays["route"][i])[:int(arrays["route_n"][i])]
            ax.plot(route[:, 1], route[:, 0], color=GRID, linewidth=6, solid_capstyle="round", zorder=1)
            obj = np.asarray(arrays["obj_pts"][i])[:, 0]
            om = np.asarray(arrays["obj_mask"][i])[:, 0] > 0.5
            ax.scatter(obj[om, 1] * S.POS, obj[om, 0] * S.POS, s=30, marker="s", color=INK2, zorder=2, label="objects")
            tgt = np.asarray(arrays["target"][i])
            tm = np.asarray(arrays["target_mask"][i]) > 0.5
            ax.plot(tgt[tm, 1], tgt[tm, 0], color=INK, linewidth=2, linestyle="--", zorder=4, label="stack (target)")
            for j, r in enumerate(rows):
                if r["name"] in preds:
                    p = preds[r["name"]][k]
                    ax.plot(p[tm, 1], p[tm, 0], color=SERIES[j % 8], linewidth=2, zorder=3, label=r["name"])
            ax.scatter([0], [0], s=40, color=INK, marker="^", zorder=5)
            dist = float(arrays["stop_distance"][i])
            if int(arrays["stop_reason"][i]) > 0 and 0 <= dist <= 120 and len(route) >= 2:
                from .nets import along
                s0, _, _ = S.route_project(np.zeros((1, 2)), route)
                (pt,), (h,) = along(route, np.array([s0[0] + dist]))
                n = np.array([-np.sin(h), np.cos(h)]) * 3.0
                ax.plot([pt[1] - n[1], pt[1] + n[1]], [pt[0] - n[0], pt[0] + n[0]], color=INK, linewidth=3, zorder=5,
                        label="stop line (front bumper)")
            ax.set_xlim(60, -60)
            ax.set_ylim(-25, 130)
            ax.set_aspect("equal")
            _style(ax, "y (left +), m", "x, m", f"{s}: v {float(arrays['ego_v'][i]):.1f} m/s, stop {S.STOP_REASONS[int(arrays['stop_reason'][i])]}")
        for ax in axes.ravel()[len(picks):]:
            ax.axis("off")
        handles, labels = axes.ravel()[0].get_legend_handles_labels()
        fig.legend(handles, labels, loc="upper right", frameon=False, fontsize=8)
        fig.suptitle("Test scenes (ego frame, x up): route grey, objects squares", x=0.01, ha="left", color=INK, fontsize=11)
        fig.tight_layout(rect=(0, 0, 0.88, 0.96))
        fig.savefig(out / "examples.png", dpi=110)
        plt.close(fig)
        made.append("examples.png")
    return made


def write(run):
    run = pathlib.Path(run)
    arrays, info, split = open_run(run)
    grid = S.grid_of(info)
    rows = rows_of(run)
    out = run / "report"
    out.mkdir(parents=True, exist_ok=True)
    versions = ", ".join(f"v{k}: {v}" for k, v in info["versions"].items())
    head = [f"# Stage B: {run.name}", "",
            f"Cache `{pathlib.Path(read_json(run / 'run.json')['cache']).name}`: {info['samples']} samples ({versions}) from "
            f"{info['episodes']} episodes in {info['groups']} groups ({info['files']} files, {info['duplicate_files']} duplicate files, "
            f"{info['duplicate_lines']} duplicate lines dropped). Output {grid.steps} points every {grid.step:g} s"
            + (f" (futures every {info['future_upsampled_from']} s interpolated)" if info.get("future_upsampled_from") else "") + ".",
            f"Split by {split['unit']} (seed {split['seed']}): train {split['train_samples']}, val {split['val_samples']}, "
            f"test {split['test_samples']} samples; test groups: {', '.join(split['groups']['test'])}." + (f" Note: {split['note']}." if split.get("note") else "")]
    if set(info["versions"]) == {"1"}:
        head += ["", "v1 samples: the ego is pinned to its lane in the simulator, so the lateral part of every target is the lane "
                 "centreline (route_cv's lateral error is near zero by construction) and there are no lane changes. "
                 "Read the numbers as a check that the pipeline runs, not as results."]
    md = "\n".join(head) + "\n\n" + tables(rows, info, split, grid) + "\n"
    made = figures(run, rows, grid, split, arrays)
    md += "\nFigures: " + ", ".join(f"`{m}`" for m in made) + "\n"
    (out / "results.md").write_text(md, encoding="utf-8", newline="\n")
    write_json(out / "results.json", {"rows": rows, "grid": info["grid"], "split": {k: split[k] for k in split if k.endswith("samples")}})
    print(f"report: {out / 'results.md'} and {len(made)} figures")
    return out / "results.md"
