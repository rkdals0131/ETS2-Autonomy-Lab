#!/usr/bin/env python3
"""Tables for README.md from out/results.csv and out/turns.csv (junction_sim) -> out/table.md."""
import csv
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'out')


def steady_offtracking(radius, hitch=.478, trailer=7.851):
    # docs/36: trailer axle radius^2 = tractor radius^2 + hitch^2 - trailer length^2 (steady turn).
    return radius - math.sqrt(radius * radius + hitch * hitch - trailer * trailer)


def load():
    results = list(csv.DictReader(open(os.path.join(OUT, 'results.csv'), encoding='utf-8')))
    turns = {t['case']: t for t in csv.DictReader(open(os.path.join(OUT, 'turns.csv'), encoding='utf-8'))}
    for r in results:
        for k, v in r.items():
            if k not in ('case', 'variant', 'controller'):
                r[k] = float(v)
    by = {}
    for r in results:
        by.setdefault(r['case'], {})[r['variant']] = r
    return turns, by


def fmt(x, digits=2):
    return '—' if x is None else f'{x:.{digits}f}'


def short(case):
    return (case.replace('_fr_r1_', '_r1_').replace('_ger_r1_', '_r1_').replace('_ger_r2_', '_r2_').replace('_fr_r2_', '_r2_')
            .replace('_narrow', '').replace('_sw_round', '_round'))


def side_label(turn):
    return '좌' if turn > 30 else '우' if turn < -30 else '직진'


def width_needed(r, width):
    # The band the swept path needs about the centreline: trailer inner reach + tractor outer reach.
    return r['trailer_inner_m'] + r['tractor_outer_m'] + width


def write_cases():
    """out/cases.csv: where each turn is (prefab uid, nodes, lane start), to drive the same junctions in the game."""
    manifest = os.path.join(HERE, 'lanes', 'manifest.json')
    if not os.path.exists(manifest):
        return
    import json
    with open(os.path.join(OUT, 'cases.csv'), 'w', encoding='utf-8', newline='') as f:
        out = csv.writer(f, lineterminator='\n')
        out.writerow(['case', 'country', 'city', 'descriptor', 'prefab', 'entry_node', 'exit_node', 'start_x', 'start_y', 's', 's_end', 'turn_deg', 'priority'])
        for m in json.load(open(manifest, encoding='utf-8')):
            out.writerow([m['id'], m['country'], m['city'], m['descriptor'], m.get('prefab', ''), m.get('entry_node', ''), m.get('exit_node', ''),
                          f"{m['start'][0]:.2f}", f"{m['start'][1]:.2f}", m['s'], m['s_end'], m['turn_deg'], m['priority']])


def main():
    write_cases()
    turns, by = load()
    real = [c for c in turns if turns[c]['country'] != 'REF']
    lines = []
    w = lines.append

    w('### 회전별 결과 (MPC, 10 km/h 고정 / 지금의 곡선 속도 규칙)\n')
    w('오차는 견인차 기준점(구동축)이 원래 차로 중심선에서 벗어난 최대값, 넘은 양은 차체가 차로 띠(중심선 ± 폭/2) 밖으로 나간 최대 거리(음수는 남은 여유)입니다. '
      '"필요 폭"은 트레일러 안쪽 끝과 견인차 바깥 끝 사이를 중심선 기준으로 잰 띠 폭입니다.\n')
    w('R최소는 원래 차로 중심선의 가장 작은 반경(3 m 창), 조향은 적용 조향(1 = 0.70 rad, 한계 0.94, MPC 제약 0.9), 입력 한계 비율은 회전 구간 ±10 m에서 조향 입력이 MPC 입력 한계 0.95에 붙어 있던 시간의 비율입니다. '
      '트레일러·견인차 차체 값은 10 km/h입니다.\n')
    w('| 회전 | 나라·도시 | 종류 | 방향 | 차로 폭 m | R최소 m | 견인차 오차 8 / 10 / 15 km/h m | 규칙 속도 진입/최소 km/h | 견인차 오차 규칙 m | 조향 최대 10 km/h | 입력 한계 비율 15 km/h / 규칙 | 트레일러 뒤축 안쪽 m | 트레일러 안쪽 넘음 m | 견인차 바깥 넘음 m | 필요 폭 m |')
    w('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
    order = sorted(real, key=lambda c: (turns[c]['country'] != 'FR', -float(turns[c]['width_m']), turns[c]['kind'] == 'roundabout', -float(turns[c]['r_min_raw_m'])))
    for c in order:
        t = turns[c]
        a, b, s8, s15 = by[c]['mpc_10'], by[c]['mpc_rule'], by[c]['mpc_8'], by[c]['mpc_15']
        width = float(t['width_m'])
        w(f"| `{short(c)}` | {t['country']} {t['city']} | {t['kind']} | {side_label(float(t['turn_deg']))} {float(t['turn_deg']):+.0f}° | {width:g} | {float(t['r_min_raw_m']):.1f} | "
          f"{s8['e_max_m']:.2f} / {a['e_max_m']:.2f} / {s15['e_max_m']:.2f} | {b['v_entry_kmh']:.0f}/{b['v_min_kmh']:.0f} | {b['e_max_m']:.2f} | {a['max_applied']:.2f} | "
          f"{s15['sat_input']:.2f} / {b['sat_input']:.2f} | {a['trailer_axle_in_m']:.2f} | {a['trailer_inner_m']:.2f} | {a['tractor_outer_m']:.2f} | {width_needed(a, width):.1f} |")
    w('')
    def spread(cases):
        return max(abs(by[c][v]['trailer_inner_m'] - by[c]['mpc_10']['trailer_inner_m']) for c in cases for v in ('mpc_8', 'mpc_12', 'mpc_15', 'mpc_rule'))
    wide = [c for c in real if float(turns[c]['r_min_raw_m']) >= 6]
    tight = [c for c in real if float(turns[c]['r_min_raw_m']) < 6]
    w(f'트레일러 안쪽 넘음이 속도(8·12·15 km/h, 규칙)에 따라 10 km/h 값과 다른 정도: 반경 6 m 이상 {len(wide)}개에서 최대 {spread(wide):.2f} m, '
      f'6 m 아래 {len(tight)}개에서 최대 {spread(tight):.2f} m(빠를수록 견인차가 바깥으로 밀려 트레일러가 덜 파고듦).\n')

    w('### 속도별 요약 (MPC, 실제 회전 %d개)\n' % len(real))
    w('| 속도 | 견인차 오차 중앙값 / 최대 m | 조향 최대(적용) | MPC 각 제약(0.89 이상) 시간 비율 최대 | 입력 포화 비율 최대 | 트레일러 안쪽 넘음 중앙값 / 최대 m | 견인차 바깥 넘음 중앙값 / 최대 m | 히치각 최대 ° |')
    w('|---|---|---|---|---|---|---|---|')
    for variant, label in (('mpc_8', '8 km/h'), ('mpc_10', '10 km/h'), ('mpc_12', '12 km/h'), ('mpc_15', '15 km/h'), ('mpc_rule', '곡선 속도 규칙'),
                           ('mpc_rule_cap12', '규칙 + 12 km/h 상한')):
        rs = [by[c][variant] for c in real if variant in by[c]]
        if not rs:
            continue
        e = [r['e_max_m'] for r in rs]
        ti = [r['trailer_inner_m'] for r in rs]
        to = [r['tractor_outer_m'] for r in rs]
        w(f"| {label} | {statistics.median(e):.2f} / {max(e):.2f} | {max(r['max_applied'] for r in rs):.2f} | {max(r['sat_mpc'] for r in rs):.2f} | {max(r['sat_input'] for r in rs):.2f} | "
          f"{statistics.median(ti):.2f} / {max(ti):.2f} | {statistics.median(to):.2f} / {max(to):.2f} | {max(r['hitch_max_deg'] for r in rs):.0f} |")
    w('')

    w('### 속도별, 차로 폭으로 나눠 (MPC, 견인차 오차 최대 m: 4.5 m 차로 / 3 m 차로)\n')
    w('| 속도 | 4.5 m 차로 중앙값 / 최대 | 3 m 차로 중앙값 / 최대 |')
    w('|---|---|---|')
    for variant, label in (('mpc_8', '8 km/h'), ('mpc_10', '10 km/h'), ('mpc_12', '12 km/h'), ('mpc_15', '15 km/h'), ('mpc_rule', '곡선 속도 규칙'), ('mpc_rule_cap12', '규칙 + 12 km/h 상한')):
        cells = []
        for wide in (True, False):
            e = [by[c][variant]['e_max_m'] for c in real if variant in by[c] and (float(turns[c]['width_m']) > 4) == wide]
            cells.append(f'{statistics.median(e):.2f} / {max(e):.2f}' if e else '—')
        w(f'| {label} | {cells[0]} | {cells[1]} |')
    w('')

    w('### 제어기·설정 비교\n')
    w('조향 거칠기는 회전 구간에서 조향 입력 u가 1초에 바뀐 양의 평균(|Δu|/s), 바퀴 각속도는 실제 앞바퀴각 변화율의 최대입니다.\n')
    w('| 설정 | 견인차 오차 중앙값 / 최대 m | 조향 거칠기 중앙값 / 최대 /s | 바퀴 각속도 최대 rad/s | 트레일러 안쪽 넘음 중앙값 / 최대 m | 견인차 바깥 넘음 중앙값 / 최대 m |')
    w('|---|---|---|---|---|---|')
    for variant, label in (('mpc_10', 'MPC (지금 기본), 10 km/h'), ('pp_10', '기존 pure pursuit, 전방 6 + 0.7·v m, 10 km/h'),
                           ('pp_short_10', 'pure pursuit, 전방 3 + 0.35·v m, 10 km/h'), ('mpc_fit4_10', 'MPC, 차로 맞춤 ±4 m·곡률 창 3 m, 10 km/h'),
                           ('mpc_tagdown_10', 'MPC, 태그축 내림(축간거리 3.68 m), 10 km/h'), ('mpc_rule', 'MPC (지금 기본), 곡선 속도 규칙'),
                           ('mpc_fit4_rule', 'MPC, 차로 맞춤 ±4 m·곡률 창 3 m, 곡선 속도 규칙')):
        rs = [by[c][variant] for c in real if variant in by[c]]
        if not rs:
            continue
        e = [r['e_max_m'] for r in rs]
        ti = [r['trailer_inner_m'] for r in rs]
        to = [r['tractor_outer_m'] for r in rs]
        iv = [r['input_variation'] for r in rs]
        w(f"| {label} | {statistics.median(e):.2f} / {max(e):.2f} | {statistics.median(iv):.2f} / {max(iv):.2f} | {max(r['wheel_rate_max'] for r in rs):.2f} | "
          f'{statistics.median(ti):.2f} / {max(ti):.2f} | {statistics.median(to):.2f} / {max(to):.2f} |')
    w('')

    w('### 완화: 회전 구간에서 따라갈 경로를 바깥으로 옮김 (MPC, 10 km/h)\n')
    w('옮기는 양은 반경 15 m 이하 구간에서 최대이고, 곡률을 ±8 m로 평균해서 진입 전부터 서서히 옮기고 출구 뒤에 돌아옵니다.\n')
    w('| 차로 | 옮긴 양 m | 트레일러 안쪽 넘음 중앙값 / 최대 m | 견인차 바깥 넘음 중앙값 / 최대 m | 트레일러가 띠 안에 든 회전 |')
    w('|---|---|---|---|---|')
    for wide, label in ((True, '4.5 m'), (False, '3 m')):
        cases = [c for c in real if (float(turns[c]['width_m']) > 4) == wide]
        for variant, shift in (('mpc_10', 0), ('mpc_shift0.5_10', .5), ('mpc_shift1.0_10', 1.0), ('mpc_shift1.5_10', 1.5)):
            rs = [by[c][variant] for c in cases if variant in by[c]]
            if not rs:
                continue
            ti = [r['trailer_inner_m'] for r in rs]
            to = [r['tractor_outer_m'] for r in rs]
            inside = sum(1 for r in rs if r['trailer_inner_m'] <= 0)
            w(f'| {label} | {shift:.1f} | {statistics.median(ti):.2f} / {max(ti):.2f} | {statistics.median(to):.2f} / {max(to):.2f} | {inside}/{len(rs)} |')
    w('')
    # Per turn, linear between the shifts: the shift that brings the trailer onto the inner edge and the
    # tractor's outer excess then, and the shift that makes both excesses equal.
    w('회전마다: 0 → 1.5 m 옮길 때 1 m당 바뀐 양, 그리고 옮긴 양 0–1.5 m를 직선으로 이어서 구한 "양쪽 넘음이 같아지는 옮김"과 그때의 넘음입니다.\n')
    w('| 차로 | 1 m 옮길 때 트레일러 안쪽 넘음 변화 중앙값 m | 1 m 옮길 때 견인차 바깥 넘음 변화 중앙값 m | 양쪽 넘음이 같아지는 옮김 중앙값 / 최대 m | 그때 넘음 중앙값 / 최대 m |')
    w('|---|---|---|---|---|')
    shifts = (('mpc_10', 0), ('mpc_shift0.5_10', .5), ('mpc_shift1.0_10', 1.0), ('mpc_shift1.5_10', 1.5))

    def solve(xs, ys):
        # x where y crosses 0, piecewise linear, extended from the last segment.
        for k in range(len(xs) - 1):
            if ys[k] >= 0 >= ys[k + 1] or ys[k] <= 0 <= ys[k + 1]:
                return xs[k] + (xs[k + 1] - xs[k]) * ys[k] / (ys[k] - ys[k + 1]) if ys[k] != ys[k + 1] else xs[k]
        slope = (ys[-1] - ys[-2]) / (xs[-1] - xs[-2])
        return xs[-1] - ys[-1] / slope if slope else math.inf

    def interp(xs, ys, x):
        k = min(max(0, next((i for i in range(len(xs) - 1) if x <= xs[i + 1]), len(xs) - 2)), len(xs) - 2)
        return ys[k] + (ys[k + 1] - ys[k]) * (x - xs[k]) / (xs[k + 1] - xs[k])

    for wide, label in ((True, '4.5 m'), (False, '3 m')):
        cases = [c for c in real if (float(turns[c]['width_m']) > 4) == wide and all(v in by[c] for v, _ in shifts)]
        if not cases:
            continue
        d_in, d_out, a_eq, o_eq = [], [], [], []
        for c in cases:
            xs = [s for _, s in shifts]
            inner = [by[c][v]['trailer_inner_m'] for v, _ in shifts]
            outer = [by[c][v]['tractor_outer_m'] for v, _ in shifts]
            d_in.append((inner[-1] - inner[0]) / xs[-1])
            d_out.append((outer[-1] - outer[0]) / xs[-1])
            e = solve(xs, [i - o for i, o in zip(inner, outer)])
            a_eq.append(e)
            o_eq.append(interp(xs, inner, e))
        w(f'| {label} | {statistics.median(d_in):+.2f} | {statistics.median(d_out):+.2f} | '
          f'{statistics.median(a_eq):.2f} / {max(a_eq):.2f} | {statistics.median(o_eq):.2f} / {max(o_eq):.2f} |')
    w('')

    refs = sorted((c for c in turns if turns[c]['country'] == 'REF'), key=lambda c: float(turns[c]['r_min_raw_m']))
    if refs:
        w('### 기준 원호 (직선 → 반경 R 90° 왼쪽 → 직선, 4.5 m 차로, MPC 10 km/h)\n')
        w('| R m | 견인차 오차 m | 조향 최대(적용) | 트레일러 뒤축 안쪽 m | 같은 R 정상 선회(docs/36 식, 유효 축) m | 트레일러 안쪽 넘음 m | 견인차 바깥 넘음 m |')
        w('|---|---|---|---|---|---|---|')
        for c in refs:
            r = by[c]['mpc_10']
            radius = int(turns[c]['descriptor'].split('R')[1])
            steady = steady_offtracking(radius)
            w(f"| {radius} | {r['e_max_m']:.2f} | {r['max_applied']:.2f} | {r['trailer_axle_in_m']:.2f} | {fmt(steady, 1)} | {r['trailer_inner_m']:.2f} | {r['tractor_outer_m']:.2f} |")
        w('')
    text = '\n'.join(lines) + '\n'
    with open(os.path.join(OUT, 'table.md'), 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    print('wrote', os.path.join(OUT, 'table.md'))


if __name__ == '__main__':
    main()
