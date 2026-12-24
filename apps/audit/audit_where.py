"""Where the truck drove, over the whole drive (apps/audit): raw signals for a person to read, no limits and
no verdicts. Pages of page_s seconds (where/*.png), each with, shaded by who drove (the network, rules, driver,
off):

- the truck's lateral offset from the lane drive_speed followed (/ets2/drive/assist, left positive);
- the map provider's distance from the nearest mapped lane while it reports the truck outside it
  (/ets2/map/lane_file/main "lane_lost"/"no_lane", or follow.log's "outside the nearest mapped lane");
- GT traffic at the truck's spot: the moving GT vehicles that passed within radius_m of where the truck
  was, over the whole recording, by heading against the truck's (same way, opposite, across);
- the GT vehicles heading the opposite way as they pass the truck: on which side and how far.
"""
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter, MultipleLocator  # noqa: E402
import numpy as np  # noqa: E402

import audit_lib as al  # noqa: E402
import audit_plots as ap  # noqa: E402

WHO_COLORS = {"off": "#d0d0d0", "driver": "#f9c9a8", "rules": "#bfe8d9", "neural": "#c6dcf6"}
WHO_KO = {"off": "꺼짐(일시정지)", "driver": "운전자", "rules": "룰베이스", "neural": "신경망"}
MOVING_MPS = 2.0
SAME_COS = 0.7
RADIUS_M = 1.5
PASS_REL_DEG = 120.0
PASS_BOX_M = (60.0, 20.0)


def who_at(sig, logs, times):
    """Index into al.WHO per time."""
    armed = sig.many("drive", "armed", times, 0.5, 0.0) > 0.5
    paused = sig.many("vehicle", "paused", times, 0.5, 0.0) > 0.5
    return al.who_drove(times, armed, paused, al.neural_switches(logs.drive["events"]))


def _moving_traffic(sig):
    """The GT vehicles' samples (not towed trailers) moving over MOVING_MPS: x, y, yaw, id, t."""
    tt, off = sig.t("traffic"), sig.f("traffic", "off")
    keep = (sig.f("traffic", "speed") > MOVING_MPS) & (sig.f("traffic", "towed_by") == 0)
    ts = np.repeat(tt, np.diff(off))
    return (sig.f("traffic", "x")[keep], sig.f("traffic", "y")[keep], sig.f("traffic", "yaw")[keep],
            sig.f("traffic", "id")[keep], ts[keep])


def traffic_at_path(sig, step_s=0.5, radius_m=RADIUS_M):
    """Every step_s along the truck's pose: (t, same, opposite, across), the number of distinct moving GT vehicles
    whose position came within radius_m of the truck's position at any time of the recording, by the cosine of
    their heading against the truck's (over SAME_COS same, under -SAME_COS opposite, between across)."""
    empty = (np.zeros(0),) * 4
    if not sig.has("traffic") or not sig.has("pose"):
        return empty
    x, y, yaw, vid, _ = _moving_traffic(sig)
    if not len(x):
        return empty
    cell = max(radius_m, 1.0)
    cx, cy = np.floor(x / cell).astype(np.int64), np.floor(y / cell).astype(np.int64)
    key = (cx << 32) + (cy & 0xffffffff)
    order = np.argsort(key, kind="stable")
    key, x, y, yaw, vid = key[order], x[order], y[order], yaw[order], vid[order]
    pt = sig.t("pose")
    times = np.arange(pt[0], pt[-1], step_s)
    px, py, pyaw = (sig.many("pose", f, times, 0.5) for f in ("x", "y", "yaw"))
    out = np.full((len(times), 3), np.nan)
    for i, (qx, qy, qh) in enumerate(zip(px, py, pyaw)):
        if not math.isfinite(qx):
            continue
        qcx, qcy = int(math.floor(qx / cell)), int(math.floor(qy / cell))
        parts = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                k = ((qcx + dx) << 32) + ((qcy + dy) & 0xffffffff)
                a, b = np.searchsorted(key, k), np.searchsorted(key, k, side="right")
                if b > a:
                    parts.append(np.arange(a, b))
        if not parts:
            out[i] = 0
            continue
        idx = np.concatenate(parts)
        idx = idx[np.hypot(x[idx] - qx, y[idx] - qy) < radius_m]
        c = np.cos(yaw[idx] - qh)
        out[i] = [len(np.unique(vid[idx][c > SAME_COS])), len(np.unique(vid[idx][c < -SAME_COS])),
                  len(np.unique(vid[idx][np.abs(c) <= SAME_COS]))]
    return times, out[:, 0], out[:, 1], out[:, 2]


def opposite_passes(sig, min_rel_deg=PASS_REL_DEG):
    """GT vehicles (not towed trailers) passing the truck: where one's position along the truck's heading
    changes sign between two traffic samples under 1 s apart while within PASS_BOX_M (ahead/behind, side) of
    the truck. Those heading more than min_rel_deg from the truck's heading: [(t, side m left positive,
    relative heading deg, its speed m/s)]."""
    if not sig.has("traffic") or not sig.has("pose"):
        return []
    tt, off = sig.t("traffic"), sig.f("traffic", "off")
    X, Y, YAW, SP = (sig.f("traffic", f) for f in ("x", "y", "yaw", "speed"))
    ID, TOW = sig.f("traffic", "id"), sig.f("traffic", "towed_by")
    px, py, pyaw = (sig.many("pose", f, tt, 0.5) for f in ("x", "y", "yaw"))
    last = {}
    out = []
    for k in range(len(tt)):
        if not math.isfinite(px[k]):
            continue
        a, b = off[k], off[k + 1]
        c, s = math.cos(pyaw[k]), math.sin(pyaw[k])
        dx, dy = X[a:b] - px[k], Y[a:b] - py[k]
        fwd, left = dx * c + dy * s, -dx * s + dy * c
        near = np.flatnonzero((np.abs(fwd) < PASS_BOX_M[0]) & (np.abs(left) < PASS_BOX_M[1]) & (TOW[a:b] == 0))
        for j in near:
            vid = int(ID[a + j])
            prev = last.get(vid)
            if prev is not None and (prev[0] > 0) != (fwd[j] > 0) and tt[k] - prev[1] < 1.0:
                rel = math.degrees((YAW[a + j] - pyaw[k] + math.pi) % (2 * math.pi) - math.pi)
                if abs(rel) > min_rel_deg:
                    out.append((float(tt[k]), float(left[j]), rel, float(SP[a + j])))
            last[vid] = (fwd[j], tt[k])
    return out


def provider_off_lane(sig, logs):
    """(t, metres, source): the provider's distance from the nearest mapped lane (NaN while it reports none)."""
    if sig.has("lane_file"):
        return sig.t("lane_file"), sig.f("lane_file", "lost_m"), "/ets2/map/lane_file/main"
    rows = al.follow_off_lane(logs.follow["status"])
    return (np.array([t for t, _ in rows]), np.array([d for _, d in rows]), "follow.log")


def _shade(ax, grid, who, legend):
    for k, name in enumerate(al.WHO):
        on = who == k
        if on.any():
            ax.fill_between(grid, 0, 1, where=on, step="post", color=WHO_COLORS[name], linewidth=0,
                            transform=ax.get_xaxis_transform(), zorder=0, label=WHO_KO[name] if legend else None)


def _clock_axis(ax, span_s):
    ax.xaxis.set_major_locator(MultipleLocator(60 if span_s > 240 else 15))
    ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: al.clock_text(v, 0)))


def _gaps(t, v, gap_s):
    """v with NaN inserted where t jumps by more than gap_s, so a line does not bridge the gap."""
    t, v = np.asarray(t, dtype=float), np.asarray(v, dtype=float)
    if len(t) < 2:
        return t, v
    cut = np.flatnonzero(np.diff(t) > gap_s) + 1
    return np.insert(t, cut, t[cut - 1] + 1e-3), np.insert(v, cut, np.nan)


def figures(sig, logs, out_dir, page_s=600.0):
    """Draw the pages to out_dir (where/where-NN-HHMMSS.png); their names relative to out_dir.parent."""
    ap._font()
    out_dir.mkdir(exist_ok=True)
    for old in out_dir.glob("*.png"):
        old.unlink()
    t_start, t_end = sig.start, sig.end
    grid = np.arange(t_start, t_end, 0.2)
    who = who_at(sig, logs, grid)
    pres_t, same, opp, across = traffic_at_path(sig)
    passes = opposite_passes(sig)
    pass_t = np.array([p[0] for p in passes])
    pass_side = np.array([p[1] for p in passes])
    lost_t, lost_m, lost_src = provider_off_lane(sig, logs)
    at, aoff = sig.t("assist"), sig.f("assist", "lateral_offset_m", math.nan)
    names = []
    n_pages = max(1, int(math.ceil((t_end - t_start) / page_s)))
    for p in range(n_pages):
        t0, t1 = t_start + p * page_s, min(t_end, t_start + (p + 1) * page_s)
        fig, axes = plt.subplots(4, 1, figsize=(16, 10.5), dpi=100, sharex=True,
                                 gridspec_kw={"height_ratios": [1.1, 0.8, 1.0, 1.0], "hspace": 0.28})
        fig.suptitle(f"트럭이 달린 곳 {al.clock_text(t0, 0)} – {al.clock_text(t1, 0)}  (바탕색: 누가 몰았나)",
                     fontsize=12, color=ap.INK, x=0.06, ha="left", y=0.93)
        g0, g1 = np.searchsorted(grid, t0), np.searchsorted(grid, t1, side="right")
        for k, ax in enumerate(axes):
            ap._style(ax)
            _shade(ax, grid[g0:g1], who[g0:g1], k == 0)
        # Lateral offset.
        ax = axes[0]
        a0, a1 = np.searchsorted(at, t0), np.searchsorted(at, t1, side="right")
        tx, vx = _gaps(at[a0:a1], aoff[a0:a1], 0.5)
        ax.plot(tx, vx, color=ap.BLUE, linewidth=0.9)
        ax.set_ylabel("m", fontsize=8, color=ap.MUTED)
        ax.set_title("drive_speed가 따르던 차로에서 옆 오프셋 (/ets2/drive/assist lateral_offset_m, 왼쪽 +, 차선 변경 땐 기준 차로가 바뀜)",
                     fontsize=9, color=ap.INK, loc="left")
        ax.legend(loc="upper left", fontsize=7, frameon=False, ncol=4)
        # Provider off lane.
        ax = axes[1]
        l0, l1 = np.searchsorted(lost_t, t0), np.searchsorted(lost_t, t1, side="right")
        if l1 > l0:
            ax.plot(lost_t[l0:l1], lost_m[l0:l1], color=ap.ORANGE, linewidth=1.2, drawstyle="steps-post", marker=".",
                    markersize=3)
        ax.set_ylabel("m", fontsize=8, color=ap.MUTED)
        ax.set_title(f"provider: 가장 가까운 지도 차로에서 떨어진 거리 (차로 밖이라고 할 때만, {lost_src})",
                     fontsize=9, color=ap.INK, loc="left")
        # Traffic directions at the truck's spot.
        ax = axes[2]
        q0, q1 = np.searchsorted(pres_t, t0), np.searchsorted(pres_t, t1, side="right")
        for vals, color, label in ((same, ap.AQUA, "같은 방향"), (opp, ap.ORANGE, "반대 방향"), (across, ap.MUTED, "가로")):
            ax.plot(pres_t[q0:q1], vals[q0:q1], color=color, linewidth=1.1, drawstyle="steps-post", label=label)
        ax.set_ylabel("대", fontsize=8, color=ap.MUTED)
        ax.set_title(f"트럭 자리 {RADIUS_M:.1f} m 안을 기록 내내 지나간 GT 차량 수 ({MOVING_MPS:.0f} m/s 넘게 움직인 것, 트럭 방향과 견준 방향별, 0.5 s마다)",
                     fontsize=9, color=ap.INK, loc="left")
        ax.legend(loc="upper left", fontsize=7, frameon=False, ncol=3)
        # Opposite-heading passes.
        ax = axes[3]
        s0, s1 = np.searchsorted(pass_t, t0), np.searchsorted(pass_t, t1, side="right")
        ax.plot(pass_t[s0:s1], pass_side[s0:s1], color=ap.INK, marker="o", markersize=3.5, linestyle="none")
        ax.set_ylabel("m (왼쪽 +)", fontsize=8, color=ap.MUTED)
        ax.set_ylim(-PASS_BOX_M[1], PASS_BOX_M[1])
        ax.set_title(f"반대 방향 GT 차량이 트럭 옆을 지난 자리 (트럭 기준 옆 거리; 오른쪽 통행 지도, 상대 방향 {PASS_REL_DEG:.0f}° 넘는 것, {s1 - s0}대)",
                     fontsize=9, color=ap.INK, loc="left")
        ax.set_xlim(t0, t1)
        _clock_axis(ax, t1 - t0)
        ax.set_xlabel("한국 시각", fontsize=8, color=ap.MUTED)
        name = f"where-{p:02d}-{al.clock_text(t0, 0).replace(':', '')}.png"
        fig.savefig(out_dir / name, bbox_inches="tight")
        plt.close(fig)
        names.append(f"{out_dir.name}/{name}")
    return names
