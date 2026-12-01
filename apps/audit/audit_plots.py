"""One figure per top anomaly (apps/audit): the map around it (the truck's path, the lane it followed,
traffic boxes, the truck's outline) and, over time, speed, lateral offset, heading error and the
driver's inputs. matplotlib (Agg); audit.py calls figure().
"""
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
import numpy as np  # noqa: E402

import audit_lib as al  # noqa: E402

# Reference palette slots 1-3 (dataviz references/palette.md, light mode) and neutrals.
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED, GRID, SHADE = "#191919", "#666666", "#e3e3e3", "#eeeeee"

_FONT = None


def _font():
    global _FONT
    if _FONT is None:
        names = {f.name for f in font_manager.fontManager.ttflist}
        _FONT = next((n for n in ("Malgun Gothic", "NanumGothic", "AppleGothic", "Noto Sans CJK KR") if n in names), "")
        if _FONT:
            plt.rcParams["font.family"] = _FONT
        plt.rcParams["axes.unicode_minus"] = False
    return _FONT


def _style(ax):
    ax.grid(True, color=GRID, linewidth=0.6)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=8)


def figure(sig, a, path, before=20.0, after=15.0):
    """Draw anomaly a (dict of audit_detect.anomaly) to path (PNG)."""
    _font()
    t0, t1 = a["t0"] - before, a["t1"] + after
    fig = plt.figure(figsize=(13, 7.2), dpi=100)
    gs = fig.add_gridspec(4, 2, width_ratios=[1.05, 1.0], hspace=0.35, wspace=0.18)
    ax_map = fig.add_subplot(gs[:, 0])
    axes = [fig.add_subplot(gs[i, 1]) for i in range(4)]
    fig.suptitle(f"{al.clock_text(a['t0'])}  {a['title']}", fontsize=12, color=INK, x=0.06, ha="left")
    fig.text(0.06, 0.925, a["evidence"][:150], fontsize=8.5, color=MUTED, ha="left")

    # Map.
    _style(ax_map)
    ax_map.set_aspect("equal", adjustable="box")
    if sig.has("pose"):
        p0, p1 = sig.window("pose", t0, t1)
        pt = sig.t("pose")[p0:p1]
        x, y = sig.f("pose", "x")[p0:p1], sig.f("pose", "y")[p0:p1]
        jump = np.concatenate([[False], np.hypot(np.diff(x), np.diff(y)) > 50])
        x, y = np.where(jump, np.nan, x), np.where(jump, np.nan, y)
        before_mask = pt <= a["t0"]
        i = sig.ragged_index("lane", a["t0"], 5.0)
        if i is not None:
            r = sig.ragged("lane", i, ("x", "y"))
            ax_map.plot(r["x"], r["y"], color=MUTED, linewidth=1.2, linestyle="--", label="따르던 차로(그때)")
        ax_map.plot(x[before_mask], y[before_mask], color=BLUE, linewidth=2, label="트럭 경로(이전)")
        ax_map.plot(x[~before_mask], y[~before_mask], color=ORANGE, linewidth=2, label="트럭 경로(이후)")
        ex, ey, eyaw = sig.pose_at(a["t0"], 2.0)
        if math.isfinite(ex):
            front = sig.at("assist", "truck_front_m", a["t0"], 1.0)
            rear = sig.at("assist", "truck_rear_m", a["t0"], 1.0)
            if not (front > 0):
                front, rear = 5.3, -2.5
            tyaw = sig.at("trailer", "yaw", a["t0"], 0.5) if sig.has("trailer") else None
            for _, box in al.truck_boxes(ex, ey, eyaw, front, rear, trailer_yaw=tyaw):
                b = np.vstack([box, box[:1]])
                ax_map.fill(b[:, 0], b[:, 1], color=BLUE, alpha=0.25, linewidth=0)
                ax_map.plot(b[:, 0], b[:, 1], color=BLUE, linewidth=1)
            j = sig.ragged_index("traffic", a["t0"], 1.0)
            if j is not None:
                tr = sig.ragged("traffic", j, ("x", "y", "yaw", "length", "width", "kind"))
                near = np.hypot(tr["x"] - ex, tr["y"] - ey) < 70
                if near.any():
                    corners = al.box_corners(tr["x"][near], tr["y"][near], tr["yaw"][near], tr["length"][near], tr["width"][near])
                    for k, box in enumerate(corners):
                        b = np.vstack([box, box[:1]])
                        ax_map.plot(b[:, 0], b[:, 1], color=MUTED, linewidth=0.8, label="교통 상자(그때)" if k == 0 else None)
            ax_map.plot([ex], [ey], marker="x", markersize=10, color=INK, linestyle="none", label="이상 시작")
            span = 90.0
            fin = np.isfinite(x)
            if fin.any():
                span = max(60.0, min(260.0, 1.1 * max(np.nanmax(x) - np.nanmin(x), np.nanmax(y) - np.nanmin(y))))
                cx, cy = (np.nanmax(x) + np.nanmin(x)) / 2, (np.nanmax(y) + np.nanmin(y)) / 2
            else:
                cx, cy = ex, ey
            ax_map.set_xlim(cx - span / 2, cx + span / 2)
            ax_map.set_ylim(cy - span / 2, cy + span / 2)
        ax_map.legend(loc="best", fontsize=8, frameon=False)
    ax_map.set_xlabel("x 동쪽 (m)", fontsize=8, color=MUTED)
    ax_map.set_ylabel("y 북쪽 (m)", fontsize=8, color=MUTED)

    def rel(tt):
        return np.asarray(tt) - a["t0"]

    def shade(ax):
        if sig.has("drive"):
            d0, d1 = sig.window("drive", t0, t1)
            tt = sig.t("drive")[d0:d1]
            armed = sig.f("drive", "armed")[d0:d1].astype(bool)
            for s, e in al.runs(armed, tt, 0.0, 0.2):
                ax.axvspan(rel(tt[s]), rel(tt[e]), color=SHADE, linewidth=0, zorder=0)
        ax.axvline(0, color=INK, linewidth=0.8, linestyle=":")
        if a["t1"] - a["t0"] > 0.2:
            ax.axvline(a["t1"] - a["t0"], color=INK, linewidth=0.8, linestyle=":")
    # Speed.
    ax = axes[0]
    _style(ax)
    shade(ax)
    if sig.has("vehicle"):
        v0, v1 = sig.window("vehicle", t0, t1)
        ax.plot(rel(sig.t("vehicle")[v0:v1]), sig.f("vehicle", "speed")[v0:v1] * 3.6, color=BLUE, linewidth=1.6, label="속도")
    if sig.has("powertrain"):
        q0, q1 = sig.window("powertrain", t0, t1)
        ax.plot(rel(sig.t("powertrain")[q0:q1]), sig.f("powertrain", "speed_limit")[q0:q1] * 3.6, color=MUTED, linewidth=1,
                linestyle="--", label="제한")
    if sig.has("assist"):
        s0, s1 = sig.window("assist", t0, t1)
        tt = sig.t("assist")[s0:s1]
        on = sig.f("assist", "acc_active")[s0:s1].astype(bool)
        ax.plot(rel(tt), np.where(on, sig.f("assist", "target_speed_mps")[s0:s1] * 3.6, np.nan), color=ORANGE, linewidth=1.2,
                label="ACC 목표")
    ax.set_ylabel("km/h", fontsize=8, color=MUTED)
    ax.legend(loc="upper left", fontsize=7, frameon=False, ncol=3)
    ax.set_title("속도 (회색 띠: 어시스트 켜짐)", fontsize=9, color=INK, loc="left")
    # Lateral offset and heading error (LCC, against the lane in use).
    for ax, field, scale, unit, title in ((axes[1], "lateral_offset_m", 1.0, "m", "차로 옆 오프셋 (왼쪽 +)"),
                                          (axes[2], "heading_error_rad", 180 / math.pi, "°", "차로 방향 오차")):
        _style(ax)
        shade(ax)
        if sig.has("assist"):
            s0, s1 = sig.window("assist", t0, t1)
            tt = sig.t("assist")[s0:s1]
            vals = sig.f("assist", field)[s0:s1] * scale
            lcc = sig.f("assist", "lcc_state")[s0:s1]
            vals = np.where(lcc > 0, vals, np.nan)
            ax.plot(rel(tt), vals, color=BLUE, linewidth=1.4)
        ax.set_ylabel(unit, fontsize=8, color=MUTED)
        ax.set_title(title, fontsize=9, color=INK, loc="left")
    # Driver inputs.
    ax = axes[3]
    _style(ax)
    shade(ax)
    if sig.has("drive"):
        d0, d1 = sig.window("drive", t0, t1)
        tt = rel(sig.t("drive")[d0:d1])
        ax.plot(tt, sig.f("drive", "steering_manual")[d0:d1], color=BLUE, linewidth=1.3, label="조향(왼쪽 +)")
        ax.plot(tt, sig.f("drive", "brake_manual")[d0:d1], color=ORANGE, linewidth=1.3, label="브레이크")
        ax.plot(tt, sig.f("drive", "throttle_manual")[d0:d1], color=AQUA, linewidth=1.3, label="가속")
    ax.set_ylim(-1.1, 1.1)
    ax.set_title("운전자 입력", fontsize=9, color=INK, loc="left")
    ax.legend(loc="upper left", fontsize=7, frameon=False, ncol=3)
    ax.set_xlabel("이상 시작부터 (s)", fontsize=8, color=MUTED)
    for ax in axes:
        ax.set_xlim(-before, a["t1"] - a["t0"] + after)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
