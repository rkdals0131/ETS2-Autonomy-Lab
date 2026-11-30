#!/usr/bin/env python3
"""Lane files for real city junction turns from the installed game's map (P2-4a, README.md).

Runs the launcher's map_lane_provider (never rebuilt) read-only on the game's archives:
  1. city centres from the SD map (--plan-route --job ,<city>), cached in lanes/cities.json,
  2. the junction prefabs around each centre (--dump-junction-near), cached in lanes/dumps/,
  3. for each chosen prefab and turn (entry node -> exit node) a route from 90 m before the entry
     to 90 m after the exit (--plan-route --to), then the one-shot lane file along that route
     (--from <route start> --route), lanes/<id>.json,
  4. lanes/manifest.json: one entry per turn with the lane's `junction` event for that prefab.
The SD map cache is built into lanes/ (about 60 s and 2 GB the first time), not the provider's
build folder. Nothing here opens the game process.

  py -3 research/junction_turn/make_lanes.py --game "D:\\SteamLibrary\\steamapps\\common\\Euro Truck Simulator 2"
"""
import argparse
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, '..', '..'))
DOTNET = os.path.join(ROOT, 'research', 'tools', 'dotnet10', 'dotnet.exe')
DLL = os.path.join(ROOT, 'bridge', 'build', 'map_lane_provider', 'Release', 'net10.0', 'map_lane_provider.dll')
LANES = os.path.join(HERE, 'lanes')
# A lane point in a French city (provider README "도시 출발"): only the start of the city-centre queries.
ANY_START = '-29885.07,-35824.3,180'

# (country, city, descriptor, kind, turns): instances within 1 km of the city centre whose every node
# leads somewhere (road first), nearest first; the first that yields a turn is used. turns: 'all'
# (every left/right), 'first2' (left and right of the first two approaches), 'round' (from the first
# approach: each exit). Turns the SD map has no truck path for (small-vehicle-only curves, e.g. the
# left turns of the narrow X junctions) are skipped.
SELECTION = [
    ('FR', 'calais', 'fr_r1_x_r1_t_narrow_tmpl', 'T', 'all'),
    ('FR', 'calais', 'fr_r1_x_r1_narrow_tmpl', 'X', 'first2'),
    ('FR', 'lille', 'fr_r2_x_r1_t_enter_tmpl', 'T', 'all'),
    ('FR', 'dijon', 'fr_r1_narrow_x_r1_t_enter_tmpl', 'T', 'all'),
    ('FR', 'reims', 'fr_r1_narrow_x_r1_enter_tmpl', 'X', 'first2'),
    ('FR', 'montpellier', 'fr_r1_minim_x_r1_t_minim_tmpl', 'T narrow', 'all'),
    ('FR', 'montpellier', 'fr_r1_narrow_x_r1_minim_t_tmpl', 'T narrow', 'all'),
    ('FR', 'bordeaux', 'fr_r1_x_r1_sw_round_narrow_tmpl', 'roundabout', 'round'),
    ('FR', 'lyon', 'fr_r2_x_r1_t_sw_round_narrow_tmpl', 'roundabout', 'round'),
    ('FR', 'lille', 'fr_r2_x_r2_sw_round_narrow_tmpl', 'roundabout', 'round'),
    ('DE', 'kassel', 'ger_r1_x_r1_t_narrow_tmpl', 'T', 'all'),
    ('DE', 'kassel', 'ger_r1_x_r1_narrow_tmpl', 'X', 'first2'),
    ('DE', 'munchen', 'ger_r2_x_r2_narrow_tmpl', 'X', 'first2'),
    ('DE', 'munchen', 'ger_r2_x_r1_t_narrow_tmpl', 'T', 'all'),
    ('DE', 'koln', 'ger_r2_x_r1_narrow_tmpl', 'X', 'first2'),
    ('DE', 'berlin', 'ger_r1_narrow_x_r1_t_enter_tmpl', 'T', 'all'),
    ('DE', 'erfurt', 'ger_r1_turn_x_r1_tmpl', 'X', 'first2'),
    ('DE', 'hannover', 'ger_r1_minim_x_r1_t_minim_tmpl', 'T narrow', 'all'),
    ('DE', 'stuttgart', 'ger_r1_x_r1_r2_sw_round_narrow_tmpl', 'roundabout', 'round'),
    ('DE', 'stuttgart', 'ger_r1_x_r2_t_sw_round_narrow_tmpl', 'roundabout', 'round'),
    ('DE', 'bremen', 'ger_r2_x_r2_t_sw_round_narrow_tmpl', 'roundabout', 'round'),
]


def provider(game, *args):
    cmd = [DOTNET, DLL, '--game', game, *args]
    env = {**os.environ, 'DOTNET_CLI_TELEMETRY_OPTOUT': '1'}
    return subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding='utf-8', errors='replace', env=env)


def cache(path, make):
    if not os.path.exists(path):
        value = make()
        if value is None:
            return None
        with open(path, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(value, f)
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def sdmap(args):
    return ['--sdmap-cache', os.path.join(LANES, 'sdmap-cache.bin')]


def city_centre(args, city):
    cities = os.path.join(LANES, 'cities.json')
    known = json.load(open(cities, encoding='utf-8')) if os.path.exists(cities) else {}
    if city not in known:
        out = os.path.join(LANES, 'tmp', 'city_' + city + '.json')
        r = provider(args.game, '--plan-route', '--from', ANY_START, '--job', ',' + city, *sdmap(args), '--out', out)
        route = out.replace('.json', '.route.json')
        if r.returncode != 0 or not os.path.exists(route):
            raise RuntimeError(f'city {city}: {r.stdout[-300:]} {r.stderr[-300:]}')
        known[city] = json.load(open(route, encoding='utf-8'))['goal']
        with open(cities, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(known, f, indent=1)
    return known[city]


def dump_near(args, name, x, y, radius):
    def make():
        r = provider(args.game, '--dump-junction-near', f'{x:.2f},{y:.2f},{radius}')
        text = r.stdout
        if r.returncode != 0 or '{' not in text:
            raise RuntimeError(f'dump {name}: {r.stderr[-300:]}')
        return json.loads(text[text.index('{'):])
    return cache(os.path.join(LANES, 'dumps', name + '.json'), make)


def wrap(deg):
    return (deg + 180) % 360 - 180


def node_directions(prefab):
    """Heading into the prefab at each node (deg, ROS world), from the node toward the curves."""
    pts = [p for c in prefab['curves'] for p in c['points']]
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    into = []
    for n in prefab['nodes']:
        h = n['out_heading_deg']
        vx, vy = cx - n['ros'][0], cy - n['ros'][1]
        if math.cos(math.radians(h)) * vx + math.sin(math.radians(h)) * vy < 0:
            h += 180
        into.append(wrap(h))
    return into


def instances(args, city, descriptor, count=3):
    """Instances whose nodes all lead somewhere: those with roads on every node first, then nearest."""
    cx, cy = city_centre(args, city)
    dump = dump_near(args, city, cx, cy, 1000)
    candidates = [p for p in dump['prefabs'] if p['descriptor'].endswith('/' + descriptor + '.ppd') and all(n['beyond'] for n in p['nodes'])]
    roads = lambda p: all(n['beyond'].startswith('road') for n in p['nodes'])
    candidates.sort(key=lambda p: (not roads(p), math.dist(p['nodes'][0]['ros'], (cx, cy))))
    return candidates[:count]


def turn_pairs(prefab, rule):
    into = node_directions(prefab)
    n = len(prefab['nodes'])
    pairs = []
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            turn = wrap(into[j] - into[i])   # out of node j = into[j] + 180; turn = out - in
            turn = wrap(turn + 180)
            pairs.append((i, j, turn))
    if rule == 'all':
        return [p for p in pairs if 45 <= abs(p[2]) <= 150]
    if rule == 'first2':
        return [p for p in pairs if p[0] in (0, 1) and 45 <= abs(p[2]) <= 150]
    if rule == 'round':
        return [p for p in pairs if p[0] == 0]
    raise ValueError(rule)


def plan(args, case, prefab, i, j, into, back, ahead):
    ni, nj = prefab['nodes'][i], prefab['nodes'][j]
    hi = math.radians(into[i])
    ho = math.radians(into[j] + 180)
    ax, ay = ni['ros'][0] - back * math.cos(hi), ni['ros'][1] - back * math.sin(hi)
    bx, by = nj['ros'][0] + ahead * math.cos(ho), nj['ros'][1] + ahead * math.sin(ho)
    out = os.path.join(LANES, 'tmp', case + '.json')
    r = provider(args.game, '--plan-route', '--from', f'{ax:.2f},{ay:.2f},{into[i]:.1f}', '--to', f'{bx:.2f},{by:.2f}',
                 *sdmap(args), '--out', out)
    route_file = out.replace('.json', '.route.json')
    if r.returncode != 0 or not os.path.exists(route_file):
        return None, route_file
    route = json.load(open(route_file, encoding='utf-8'))
    for item in route['items']:
        if item['kind'] == 'prefab' and item['uid'] == prefab['uid']:
            if item['entry_node'] == ni['uid'] and item['exit_node'] == nj['uid']:
                return route, route_file
            return None, route_file
    return None, route_file


def lane_from_route(args, case, route, route_file, prefab, left_turn):
    """One-shot lane file along the route, from its first point (on the lane the turn needs)."""
    poly = route['polyline']
    first = route['items'][0]
    lanes = first.get('lanes') or 1
    ok = first.get('lanes_ok') or [0]
    rank = min(ok) if left_turn else max(ok)
    lateral = ((lanes - 1) / 2 - rank) * 4.5       # left of the lanes' centre line (provider lane grid)
    out = os.path.join(LANES, case + '.json')
    for k in range(0, min(4, len(poly) - 1)):
        x0, y0 = poly[k][0], poly[k][1]
        m = next((m for m in range(k + 1, len(poly)) if math.dist(poly[m][:2], (x0, y0)) > 3), None)
        if m is None:
            break
        h = math.atan2(poly[m][1] - y0, poly[m][0] - x0)
        for shift in (lateral, lateral + .5, lateral - .5):
            x, y = x0 - shift * math.sin(h), y0 + shift * math.cos(h)
            r = provider(args.game, '--from', f'{x:.2f},{y:.2f},{math.degrees(h):.2f}', '--route', route_file,
                         '--distance-m', f"{route['length_m'] + 30:.0f}", '--out', out)
            if r.returncode != 0 or not os.path.exists(out):
                continue
            lane = json.load(open(out, encoding='utf-8'))
            events = lane.get('events', [])
            junction = [e for e in events if e['type'] == 'junction' and e['prefab'] == prefab['uid']]
            mismatch = [e for e in events if e['type'] == 'route_lane_mismatch' and e['prefab'] == prefab['uid']]
            if junction and not mismatch:
                return lane, junction[0]
    return None, None


# Reference turns without the map: 90 m straight, a 90 deg left arc of radius R, 90 m straight
# (points 1.5 m apart like the provider's), for the steady-state table of docs/36.
REFERENCE_RADII = (8, 10, 12, 15)


def reference_lanes():
    out = []
    for radius in REFERENCE_RADII:
        case = f'ref_arc_r{radius}_L'
        arc = radius * math.pi / 2
        total = 90 + arc + 90
        points = []
        for k in range(int(total / 1.5) + 1):
            s = k * 1.5
            if s <= 90:
                points.append([s, 0.0])
            elif s <= 90 + arc:
                th = (s - 90) / radius
                points.append([90 + radius * math.sin(th), radius - radius * math.cos(th)])
            else:
                points.append([90 + radius, radius + s - 90 - arc])
        lane = {'frame_id': 'world', 'lane_width_m': 4.5, 'points': points, 'end_reason': 'reference', 'events': []}
        with open(os.path.join(LANES, case + '.json'), 'w', encoding='utf-8', newline='\n') as f:
            json.dump(lane, f)
        out.append({'id': case, 'country': 'REF', 'city': '-', 'descriptor': f'arc R{radius}', 'kind': 'reference arc',
                    'prefab': '', 'lane': f'lanes/{case}.json', 'lane_width_m': 4.5, 's': 90.0, 's_end': round(90 + arc, 2),
                    'turn_deg': 90.0, 'priority': 0, 'start': [0.0, 0.0], 'length_m': round(total, 1)})
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--game', default=os.environ.get('ETS2_DIR'))
    parser.add_argument('--only', help='comma-separated case ids')
    parser.add_argument('--reference-only', action='store_true', help='only (re)write the reference arcs into the existing manifest')
    args = parser.parse_args()
    for d in (LANES, os.path.join(LANES, 'dumps'), os.path.join(LANES, 'tmp')):
        os.makedirs(d, exist_ok=True)
    if args.reference_only:
        path = os.path.join(LANES, 'manifest.json')
        manifest = [m for m in json.load(open(path, encoding='utf-8')) if m['country'] != 'REF'] + reference_lanes()
        with open(path, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(manifest, f, indent=1)
        print(f'{len(manifest)} turns')
        return 0
    if not args.game:
        parser.error('--game (or ETS2_DIR) is required')
    manifest = reference_lanes()
    failures = []
    for country, city, descriptor, kind, rule in SELECTION:
        candidates = instances(args, city, descriptor)
        if not candidates:
            failures.append(f'{city} {descriptor}: no instance whose nodes all lead somewhere')
            continue
        short = descriptor.replace('_tmpl', '')
        for prefab in candidates:
            into = node_directions(prefab)
            made, skipped = [], []
            for i, j, turn in turn_pairs(prefab, rule):
                side = 'L' if turn > 30 else 'R' if turn < -30 else 'S'
                case = f'{country.lower()}_{city}_{short}_{i}{j}{side}'
                if args.only and case not in args.only.split(','):
                    continue
                route = None
                for back, ahead in ((90, 90), (60, 60), (40, 40), (90, 40), (40, 90)):
                    route, route_file = plan(args, case, prefab, i, j, into, back, ahead)
                    if route:
                        break
                if not route:
                    skipped.append(f'{case} ({prefab["uid"]}): no truck route through nodes {i}->{j}')
                    continue
                lane, event = lane_from_route(args, case, route, route_file, prefab, turn > 0)
                if lane is None:
                    skipped.append(f'{case} ({prefab["uid"]}): no lane file along the route')
                    continue
                if event['s'] < 15:
                    # The route starts inside the junction (its approach is a company or another prefab).
                    skipped.append(f"{case} ({prefab['uid']}): no road approach (junction at s {event['s']})")
                    continue
                if kind != 'roundabout' and abs(wrap(event['turn_deg'] - turn)) > 30:
                    skipped.append(f"{case} ({prefab['uid']}): lane turn {event['turn_deg']} vs nodes {turn:.0f}")
                    continue
                made.append({'id': case, 'country': country, 'city': city, 'descriptor': descriptor, 'kind': kind,
                             'prefab': prefab['uid'], 'entry_node': i, 'exit_node': j, 'node_turn_deg': round(turn, 1),
                             'lane': os.path.relpath(os.path.join(LANES, case + '.json'), HERE).replace('\\', '/'),
                             'lane_width_m': lane['lane_width_m'], 's': event['s'], 's_end': event['s_end'],
                             'turn_deg': event['turn_deg'], 'priority': event['priority'], 'start': lane['points'][0][:2],
                             'length_m': round(sum(math.dist(a[:2], b[:2]) for a, b in zip(lane['points'], lane['points'][1:])), 1)})
                print(f"{case}: turn {event['turn_deg']} s {event['s']}-{event['s_end']} width {lane['lane_width_m']}", flush=True)
            failures += skipped
            if made:
                manifest += made
                break
    with open(os.path.join(LANES, 'manifest.json'), 'w', encoding='utf-8', newline='\n') as f:
        json.dump(manifest, f, indent=1)
    for line in failures:
        print('skipped', line)
    print(f'{len(manifest)} turns, {len(failures)} skipped')
    return 0


if __name__ == '__main__':
    sys.exit(main())
