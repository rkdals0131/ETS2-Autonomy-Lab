#!/usr/bin/env python3
"""Regenerates out/results.csv, out/turns.csv, out/table.md and out/swept_paths.png (README.md).

  pixi run cmake -S research/junction_turn -B research/junction_turn/build -G Ninja -DCMAKE_BUILD_TYPE=Release
  pixi run cmake --build research/junction_turn/build
  py -3 research/junction_turn/run_study.py [--lanes --game <ETS2 folder>] [--jobs 4]

--lanes first rebuilds the lane files with make_lanes.py (the map_lane_provider, read-only on the
game's archives); without it the existing lanes/manifest.json is used (the reference arcs are
always rewritten). The simulation runs in --jobs processes, one share of the turns each.
"""
import argparse
import csv
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'out')
EXE = os.path.join(HERE, 'build', 'junction_sim.exe' if os.name == 'nt' else 'junction_sim')
MANIFEST = os.path.join(HERE, 'lanes', 'manifest.json')
# Runs drawn in out/swept_paths.png: a 4.5 m T right turn, a left turn, a 3 m narrow turn, the
# same right turn with the path moved 1 m outward.
FIGURE = ['de_kassel_ger_r1_x_r1_t_narrow_02R:mpc_10', 'de_kassel_ger_r1_x_r1_t_narrow_01L:mpc_10',
          'fr_montpellier_fr_r1_minim_x_r1_t_minim_02R:mpc_10', 'de_kassel_ger_r1_x_r1_t_narrow_02R:mpc_shift1.0_10']


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--lanes', action='store_true')
    parser.add_argument('--game', default=os.environ.get('ETS2_DIR'))
    parser.add_argument('--jobs', type=int, default=4)
    args = parser.parse_args()
    py = sys.executable
    if args.lanes:
        subprocess.run([py, os.path.join(HERE, 'make_lanes.py'), '--game', args.game], check=True)
    subprocess.run([py, os.path.join(HERE, 'make_lanes.py'), '--reference-only'], check=True)
    if not os.path.exists(EXE):
        sys.exit(f'{EXE} is missing: build it first (see the docstring)')
    os.makedirs(OUT, exist_ok=True)
    shards = []
    for k in range(args.jobs):
        res, turns = os.path.join(OUT, f'results.{k}.csv'), os.path.join(OUT, f'turns.{k}.csv')
        cmd = [EXE, '--manifest', MANIFEST, '--out', res, '--turns', turns, '--shard', f'{k}/{args.jobs}']
        shards.append((subprocess.Popen(cmd, stderr=subprocess.DEVNULL), res, turns))
    for proc, _, _ in shards:
        if proc.wait() != 0:
            sys.exit('junction_sim failed')
    # Position traces of the figure's runs.
    subprocess.run([EXE, '--manifest', MANIFEST, '--out', os.path.join(OUT, 'traces', 'figure.csv'),
                    '--cases', ','.join(sorted({r.split(':')[0] for r in FIGURE})),
                    '--variants', ','.join(sorted({r.split(':')[1] for r in FIGURE})),
                    '--trace-dir', os.path.join(OUT, 'traces'), '--trace', ','.join(FIGURE)], check=True, stderr=subprocess.DEVNULL)
    for name, index in (('results.csv', 1), ('turns.csv', 2)):
        rows, header = [], None
        for shard in shards:
            with open(shard[index], encoding='utf-8') as f:
                reader = csv.reader(f)
                header = next(reader)
                rows += list(reader)
            os.remove(shard[index])
        rows.sort(key=lambda r: r[0])
        with open(os.path.join(OUT, name), 'w', encoding='utf-8', newline='') as f:
            writer = csv.writer(f, lineterminator='\n')
            writer.writerow(header)
            writer.writerows(rows)
    subprocess.run([py, os.path.join(HERE, 'report.py')], check=True, stdout=subprocess.DEVNULL)
    subprocess.run([py, os.path.join(HERE, 'plot_turns.py'), os.path.join(OUT, 'traces'), os.path.join(OUT, 'swept_paths.png'), *FIGURE], check=True)
    print('wrote', os.path.join(OUT, 'results.csv'), os.path.join(OUT, 'turns.csv'), os.path.join(OUT, 'table.md'), os.path.join(OUT, 'swept_paths.png'))


if __name__ == '__main__':
    main()
