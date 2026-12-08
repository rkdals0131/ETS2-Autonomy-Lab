# Writes yard_tag_lowered.json for yard_rig_lift_test from two recorded drives (bridge/recordings, git-ignored):
#   20261208-132816-b7063dfc  park with the tag axle lowered (failed): wheel configuration and contact,
#                             the reverse of plan 8 (14:00:24.5-33.3 KST: applied steering and speed at the
#                             vehicle state's times, the hitch angle from the GT tractor and trailer yaw),
#                             plan 8's reverse segment (every second point) and the state where it began;
#   20261207-030828-b303b1c8  park with the tag axle raised (succeeded): wheel configuration and contact.
# Run with the mcap/mcap_ros2 Python environment:
#   python tests/fixtures/make_yard_tag_lowered.py [recordings dir]
import datetime, json, math, sys
from pathlib import Path
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[2] / 'bridge' / 'recordings'
KST = datetime.timezone(datetime.timedelta(hours=9))
LOWERED = '20261208-132816-b7063dfc'
RAISED = '20261207-030828-b303b1c8'


def ns(y, mo, d, h, m, s):
    return int(datetime.datetime(y, mo, d, h, m, 0, tzinfo=KST).timestamp() * 1e9 + s * 1e9)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def messages(bag, topics, start=None, end=None):
    with open(ROOT / bag / 'bag' / 'bag_0.mcap', 'rb') as f:
        r = make_reader(f, decoder_factories=[DecoderFactory()])
        kw = {}
        if start is not None:
            kw = dict(start_time=start, end_time=end)
        for _, ch, msg, m in r.iter_decoded_messages(topics=topics, **kw):
            yield ch.topic, msg.log_time, m


def wheels(bag, at):
    cfg = next(m for _, _, m in messages(bag, ['/ets2/sensors/config']))
    state = next(m for _, _, m in messages(bag, ['/ets2/wheels/state'], at, at + int(2e9)))
    v = json.loads(cfg.data)['vehicle']
    return {'wheels': [{'index': w['index'], 'x_m': round(w['position_base_m'][0], 4), 'steerable': bool(w.get('steerable', False)),
                        'liftable': bool(w.get('liftable', False))} for w in v['wheels']],
            'on_ground': {str(i): bool(g) for i, g in zip(state.index, state.on_ground)},
            'lift': {str(i): round(float(x), 3) for i, x in zip(state.index, state.lift)}}


def interp(series, t):
    lo, hi = 0, len(series) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if series[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    (t0, a), (t1, b) = series[lo], series[hi]
    return a if t1 == t0 else a + (b - a) * (t - t0) / (t1 - t0)


def unwrap(series):
    out, prev, add = [], None, 0.0
    for t, a in series:
        if prev is not None:
            add += math.remainder(a - prev, 2 * math.pi) - (a - prev)
        out.append((t, a + add))
        prev = a
    return out


def main():
    t0, t1 = ns(2026, 12, 8, 14, 0, 24.5), ns(2026, 12, 8, 14, 0, 33.3)
    vs, act, ego, trl, pose = [], [], [], [], []
    topics = ['/ets2/vehicle/state', '/ets2/vehicle/actuation', '/ets2/ground_truth/ego/pose', '/ets2/ground_truth/trailer/pose']
    for tp, t, m in messages(LOWERED, topics, t0 - int(1e9), t1 + int(1e9)):
        if tp == '/ets2/vehicle/state':
            vs.append((t, m.speed_mps))
        elif tp == '/ets2/vehicle/actuation':
            act.append((t, m.steering_applied))
        elif tp == '/ets2/ground_truth/ego/pose':
            ego.append((t, yaw(m.pose.orientation)))
            pose.append((t, m.pose.position.x, m.pose.position.y))
        else:
            trl.append((t, yaw(m.pose.orientation)))
    ego_u, trl_u = unwrap(ego), unwrap(trl)

    def hitch(t):
        return math.remainder(interp(ego_u, t) - interp(trl_u, t), 2 * math.pi)

    rows = [[round((t - t0) / 1e9, 4), round(v, 4), round(interp(act, t), 4)] for t, v in vs if t0 <= t <= t1]
    replay = {'from': '2026-12-08 14:00:24.5 KST', 'to': '14:00:33.3', 'hitch_start_rad': round(hitch(t0), 5),
              'hitch_end_rad': round(hitch(t1), 5), 'rows_t_speed_applied': rows}

    plan = None
    for _, t, m in messages(LOWERED, ['/ets2/planning/yard_path']):
        if m.plan_id == 8 and m.points:
            plan = m
            break
    rev = [p for p in plan.points if p.direction < 0]
    keep = rev[::2] if (len(rev) - 1) % 2 == 0 else rev[::2] + [rev[-1]]
    points = [[round(p.s_m - rev[0].s_m, 4), round(p.x_m, 4), round(p.y_m, 4), round(p.yaw_rad, 6), round(p.hitch_rad, 6),
               round(p.curvature_per_m, 6), round(p.steer_wheel_rad, 6), round(p.v_mps, 4)] for p in keep]
    ex, ey = interp([(t, x) for t, x, _ in pose], t0), interp([(t, y) for t, _, y in pose], t0)
    plan8 = {'plan_id': 8, 'hitch_offset_m': plan.hitch_offset_m, 'trailer_wheelbase_m': plan.trailer_wheelbase_m,
             'goal': [plan.goal_kind, plan.goal_x_m, plan.goal_y_m, plan.goal_yaw_rad, plan.tol_long_m, plan.tol_lat_m, plan.tol_yaw_rad],
             'reverse_points_s_x_y_yaw_hitch_curvature_steer_v': points,
             'start': {'x_m': round(ex, 4), 'y_m': round(ey, 4), 'yaw_rad': round(math.remainder(interp(ego_u, t0), 2 * math.pi), 6),
                       'hitch_rad': round(hitch(t0), 6), 'steer_applied': round(interp(act, t0), 4)}}
    out = {'lowered': {'bag': LOWERED, **wheels(LOWERED, ns(2026, 12, 8, 14, 0, 30))},
           'raised': {'bag': RAISED, **wheels(RAISED, ns(2026, 12, 7, 3, 37, 0))},
           'replay': replay, 'plan8': plan8}
    dst = Path(__file__).with_name('yard_tag_lowered.json')
    dst.write_text(json.dumps(out, separators=(',', ':')) + '\n')
    print(dst, len(rows), 'replay rows', len(points), 'plan points', 'hitch %.2f -> %.2f deg' % (math.degrees(replay['hitch_start_rad']), math.degrees(replay['hitch_end_rad'])))


if __name__ == '__main__':
    main()
