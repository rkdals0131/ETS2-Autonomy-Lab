#!/usr/bin/env python3
"""Swept paths of traced runs (junction_sim --trace-dir ... --trace case:variant) over the lane band.

  py -3 research/junction_turn/plot_turns.py <trace dir> <png> [case:variant ...]
Draws the lane band (centreline +- width/2) from lanes/<case>.json, the vehicle outline every 3 s,
the paths of the rear point, the tractor's front corners, the trailer's rear corners and last axle.
The outline geometry is junction_sim.cpp's Geometry (tag raised).
"""
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = os.path.dirname(os.path.abspath(__file__))
for name in ('Malgun Gothic', 'NanumGothic', 'AppleGothic'):
    if any(f.name == name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = name
        break
plt.rcParams['axes.unicode_minus'] = False

# junction_sim.cpp Geometry
WHEELBASE, FRONT_OVERHANG, CAB_HALF, CAB_REAR = 3.158, 1.5, 1.25, 2.0
HITCH, TRAILER_FRONT, TRAILER_REAR, TRAILER_HALF = .478, 1.73, 11.87, 1.275


def offset_line(points, d):
    out = []
    for k, (x, y) in enumerate(points):
        a = points[max(0, k - 1)]
        b = points[min(len(points) - 1, k + 1)]
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        out.append((x - d * math.sin(h), y + d * math.cos(h)))
    return out


def outlines(x, y, yaw, hitch):
    c, s = math.cos(yaw), math.sin(yaw)
    tractor = [(x + d * c - w * s, y + d * s + w * c) for d, w in
               ((WHEELBASE + FRONT_OVERHANG, CAB_HALF), (WHEELBASE + FRONT_OVERHANG, -CAB_HALF), (-CAB_REAR, -CAB_HALF), (-CAB_REAR, CAB_HALF))]
    hx, hy = x - HITCH * c, y - HITCH * s
    ct, st = math.cos(yaw - hitch), math.sin(yaw - hitch)
    trailer = [(hx - d * ct - w * st, hy - d * st + w * ct) for d, w in
               ((-TRAILER_FRONT, TRAILER_HALF), (-TRAILER_FRONT, -TRAILER_HALF), (TRAILER_REAR, -TRAILER_HALF), (TRAILER_REAR, TRAILER_HALF))]
    return tractor, trailer


def main():
    trace_dir, png = sys.argv[1], sys.argv[2]
    runs = sys.argv[3:]
    manifest = {m['id']: m for m in json.load(open(os.path.join(HERE, 'lanes', 'manifest.json'), encoding='utf-8'))}
    cols = min(2, len(runs))
    rows_n = math.ceil(len(runs) / cols)
    fig, axes = plt.subplots(rows_n, cols, figsize=(6.2 * cols, 6.0 * rows_n), squeeze=False)
    for ax, run in zip(axes.flat, runs):
        case, variant = run.split(':')
        m = manifest[case]
        lane = json.load(open(os.path.join(HERE, m['lane']), encoding='utf-8'))
        rows = list(csv.DictReader(open(os.path.join(trace_dir, f'{case}__{variant}.csv'), encoding='utf-8')))
        pts = [tuple(p[:2]) for p in lane['points']]
        # Centre on the lane point in the middle of the junction span.
        acc, mid = 0.0, pts[0]
        for a, b in zip(pts, pts[1:]):
            acc += math.dist(a, b)
            if acc >= (m['s'] + m['s_end']) / 2:
                mid = b
                break
        cx, cy = mid
        pts = [p for p in pts if math.dist(p, (cx, cy)) < 70]
        w = m['lane_width_m']
        left, right = offset_line(pts, w / 2), offset_line(pts, -w / 2)
        ax.fill([p[0] for p in left] + [p[0] for p in reversed(right)], [p[1] for p in left] + [p[1] for p in reversed(right)],
                color='0.88', zorder=0, label=f'차로 띠 ({w:g} m)')
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color='0.45', lw=.9, ls='--', zorder=1, label='차로 중심선')
        # Outlines every 3 s near the junction (trace rows are 0.1 s apart).
        for k, r in enumerate(rows):
            if k % 30 or math.dist((float(r["x"]), float(r["y"])), (cx, cy)) > 30:
                continue
            tractor, trailer = outlines(float(r['x']), float(r['y']), float(r['yaw']), float(r['hitch']))
            for poly, color in ((trailer, '#d62728'), (tractor, '#2ca02c')):
                ax.fill([p[0] for p in poly], [p[1] for p in poly], color=color, alpha=.07, zorder=2)
                ax.plot([p[0] for p in poly + poly[:1]], [p[1] for p in poly + poly[:1]], color=color, lw=.5, alpha=.5, zorder=2)
        ax.plot([float(r['x']) for r in rows], [float(r['y']) for r in rows], color='#1f77b4', lw=1.6, zorder=3, label='견인차 기준점(구동축)')
        for key, color, label in (('front_left', '#2ca02c', '견인차 앞 모서리'), ('front_right', '#2ca02c', None),
                                  ('rear_left', '#d62728', '트레일러 뒤 모서리'), ('rear_right', '#d62728', None),
                                  ('axle', '#ff7f0e', '트레일러 마지막 축')):
            ax.plot([float(r[key + '_x']) for r in rows], [float(r[key + '_y']) for r in rows], color=color, lw=1.1, zorder=3, label=label)
        ax.set_aspect('equal')
        ax.set_xlim(cx - 28, cx + 28)
        ax.set_ylim(cy - 28, cy + 28)
        shift = variant.replace('mpc_shift', '').split('_')[0] if 'shift' in variant else None
        what = f'경로를 바깥으로 {shift} m 옮김' if shift else '차로 중심선 그대로'
        side = '좌회전' if m['turn_deg'] > 30 else '우회전' if m['turn_deg'] < -30 else '직진'
        ax.set_title(f"{m['city']} {m['descriptor'].replace('_tmpl', '')} {side}\n{what}, MPC 10 km/h, 차로 {w:g} m", fontsize=9)
        ax.tick_params(labelsize=7)
    for ax in list(axes.flat)[len(runs):]:
        ax.axis('off')
    axes.flat[0].legend(fontsize=7, loc='lower left')
    fig.tight_layout()
    fig.savefig(png, dpi=90)


if __name__ == '__main__':
    main()
