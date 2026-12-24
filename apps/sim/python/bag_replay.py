"""녹화의 한 구간을 도시 시뮬레이터에서 다시 주행한다.

주변 차량은 기록된 경로와 시각을 따르고 트럭만 정책이 몬다. 트럭이 길을 막을 때만 주변 차가
속도를 줄인다. 신호는 기록된 주기와 그 순간의 위상을, 트럭은 기록된 자세와 속도, 기어,
조향, 질량을 쓴다. 도로와 고정 물체는 기록된 경로를 게임 지도에서 잘라 만든다.

    python apps/sim/python/bag_replay.py bridge/recordings/<세션>/bag <폴더> --at 200 260 --seconds 60

--at은 녹화 시작부터의 초다. <폴더>/plan.json을 vec_eval.py --plan에 넘긴다.
"""
import argparse
import bisect
import json
import math
from pathlib import Path

import city_strips as strips
from sil_replay import stamp, yaw

TRAFFIC = "ground_truth/traffic"
LIGHTS = "ground_truth/semaphores"
POSE = "ground_truth/ego/pose"
TRUCK = ("vehicle/state", "vehicle/actuation", "vehicle/powertrain", "drive/state", "vehicle/trailers")
GREEN, AMBER, RED, RED_AMBER = 8, 1, 2, 4
KIND_LIGHT, BLINKER_UNKNOWN = 1, 128
STEP_S = .1
# 게임의 AI 위치는 화면 프레임보다 드물게 갱신되어 같은 값과 두 걸음이 섞인다.
SMOOTH_S = .042
LOST_S = .5
MODEL = "apps/learn/runs/v3-stage5/v3/r0_s5/best.pt"


def window(bag, topics, begin=None, end=None):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    first = None
    for path in sorted(bag.glob("*.mcap")) if bag.is_dir() else [bag]:
        with path.open("rb") as stream:
            reader = make_reader(stream, decoder_factories=[DecoderFactory()])
            if first is None:
                first = reader.get_summary().statistics.message_start_time
            span = {}
            if begin is not None:
                span["starting_at"] = first+int(begin*1e9)
            if end is not None:
                span["ending_before"] = first+int(end*1e9)
            for _, channel, _, m in reader.iter_decoded_messages(topics=["/ets2/"+k for k in topics], **span):
                yield channel.topic.removeprefix("/ets2/"), m


def split(times):
    """관측이 끊긴 곳에서 나눈 번호 구간."""
    cuts = [0]+[i for i in range(1, len(times)) if times[i]-times[i-1] > LOST_S]+[len(times)]
    return [(a, b) for a, b in zip(cuts, cuts[1:]) if b > a]


def resample(rows):
    """(t, x, y, z, yaw, v, a, blinker)를 STEP_S 간격으로 줄인다. 위치는 앞뒤가 같은 폭의 평균이다."""
    times = [r[0] for r in rows]
    if all(math.dist(r[1:3], rows[0][1:3]) < .05 for r in rows):
        picks = [0, len(rows)-1] if len(rows) > 1 else [0]
    else:
        picks, due = [], -math.inf
        for i, t in enumerate(times):
            if t >= due-1e-6 or i == len(rows)-1:
                picks.append(i)
                due = t+STEP_S
    result = []
    for i in picks:
        half = min(SMOOTH_S, times[i]-times[0], times[-1]-times[i])
        a, b = bisect.bisect_left(times, times[i]-half-1e-6), bisect.bisect_right(times, times[i]+half+1e-6)
        x, y, z = (sum(r[k] for r in rows[a:b])/(b-a) for k in (1, 2, 3))
        t, *_, h, v, acc, blinker = rows[i]
        result.append([round(t, 3), round(x, 3), round(y, 3), round(z, 3), round(h, 4), round(v, 3),
                       round(acc, 3) if math.isfinite(acc) else None, blinker])
    return result


def vehicles(messages, origin):
    """차량별 관측 구간. group은 견인 관계의 맨 앞 차 번호다."""
    seen = {}
    for m in messages:
        if not m.available:
            continue
        t = (stamp(m)-origin)*1e-9
        for i, uid in enumerate(m.id):
            kind = m.kind[i] if i < len(m.kind) else ""
            entry = seen.setdefault(uid, dict(size=None, towed_by=0, parked=kind.startswith("parked_"), rows=[]))
            entry["size"] = (m.length_m[i], m.width_m[i], m.height_m[i])
            entry["towed_by"] = m.towed_by[i] if i < len(m.towed_by) else 0
            if not entry["rows"] or t > entry["rows"][-1][0]:
                entry["rows"].append((t, m.x[i], m.y[i], m.z[i], m.yaw[i], m.speed_mps[i],
                                      m.accel_mps2[i] if i < len(m.accel_mps2) else math.nan,
                                      m.blinker_state[i] if i < len(m.blinker_state) else BLINKER_UNKNOWN))
    tracks = []
    for uid, entry in seen.items():
        head = uid
        for _ in range(8):
            ahead = seen.get(head, {}).get("towed_by", 0)
            if ahead not in seen:
                break
            head = ahead
        times = [r[0] for r in entry["rows"]]
        for a, b in split(times):
            tracks.append(dict(id=uid, group=head, towed_by=entry["towed_by"], parked=entry["parked"],
                               size=[round(v, 3) for v in entry["size"]], samples=resample(entry["rows"][a:b])))
    return tracks


def phase(state, remaining, plan):
    """주기 안의 위치. 순서는 녹색, 황색, 적색, 적황색이다."""
    ends = {GREEN: plan["green_s"]}
    ends[AMBER] = ends[GREEN]+plan["amber_s"]
    ends[RED] = ends[AMBER]+plan["red_s"]
    ends[RED_AMBER] = plan["cycle_s"]
    return ends[state]-remaining


def lit(plan, t):
    s = (t+plan["origin_s"]+plan["offset_s"]) % plan["cycle_s"]
    for state, key in ((GREEN, "green_s"), (AMBER, "amber_s"), (RED, "red_s")):
        if s < plan[key]:
            return state
        s -= plan[key]
    return RED_AMBER


def lights(messages, origin):
    """신호별 주기와, 시각 0에서의 공통 시각. 기록과 상태가 일치하는 비율을 함께 돌려준다."""
    fields = ("green_s", "amber_s", "red_s", "red_amber_s", "cycle_s", "offset_s")
    plans, observed = {}, []
    for m in messages:
        if not m.available:
            continue
        t = (stamp(m)-origin)*1e-9
        for i, (uid, number) in enumerate(zip(m.prefab_uid, m.number)):
            if m.kind[i] != KIND_LIGHT or m.state[i] not in (GREEN, AMBER, RED, RED_AMBER):
                continue
            observed.append((t, (uid, number), m.state[i]))
            if (uid, number) in plans:
                continue
            plan = {k: getattr(m, k)[i] for k in fields}
            if all(map(math.isfinite, (*plan.values(), m.time_remaining_s[i]))) and plan["cycle_s"] > 1:
                plan["origin_s"] = phase(m.state[i], m.time_remaining_s[i], plan)-t-plan["offset_s"]
                plans[uid, number] = plan
    known = [(t, key, state) for t, key, state in observed if key in plans]
    same = sum(lit(plans[key], t) == state for t, key, state in known)
    rows = [dict(prefab=f"{uid:x}", semaphore=number, **{k: round(v, 3) for k, v in plan.items()})
            for (uid, number), plan in sorted(plans.items())]
    return rows, same/len(known) if known else None


def cut(route, track, margin_m):
    """기록된 경로에서 이 구간과 그 앞 margin_m을 덮는 항목 범위."""
    line = route["polyline"]
    cum = strips._cum(line)
    scale = route["length_m"]/cum[-1]

    def along(x, y, h):
        best = (math.inf, 0.)
        for i, (a, b) in enumerate(zip(line, line[1:])):
            dx, dy = b[0]-a[0], b[1]-a[1]
            size = dx*dx+dy*dy
            if dx*math.cos(h)+dy*math.sin(h) <= 0:
                continue
            u = min(1., max(0., ((x-a[0])*dx+(y-a[1])*dy)/size))
            best = min(best, (math.hypot(a[0]+u*dx-x, a[1]+u*dy-y), cum[i]+u*math.sqrt(size)))
        return best[1]*scale

    begin, end = along(*track[0]), along(*track[-1])
    starts = [float(i["s_start_m"]) for i in route["items"]]
    if end < begin:
        raise ValueError("트럭이 기록된 경로를 따라가지 않은 구간입니다.")
    first = max(0, bisect.bisect_right(starts, begin)-2)
    last = bisect.bisect_right(starts, end+margin_m)
    return first, max(last, first+1)


def truck(messages):
    """자율주행이 켜진 첫 프레임의 트럭 상태와 이후의 실제 주행."""
    frames, poses, mass = {}, {}, math.nan
    for topic, m in messages:
        if topic == POSE:
            poses[stamp(m)] = m.pose
        elif topic == "drive/assist":
            if math.isfinite(m.mass_kg) and math.isnan(mass):
                mass = m.mass_kg
        elif topic in TRUCK:
            frames.setdefault(m.sdk_frame, {})[topic] = m
    start, driven, limits = None, [], []
    for _, data in sorted(frames.items()):
        state = data.get("vehicle/state")
        if state is None or state.paused or stamp(state) not in poses:
            continue
        pose = poses[stamp(state)]
        h = yaw(pose.orientation)
        if start is None:
            if len(data) != len(TRUCK) or not data["drive/state"].active:
                continue
            act, trailers = data["vehicle/actuation"], data["vehicle/trailers"].trailers
            towed = next((q for q in trailers if q.connected and q.pose_available), None)
            base = [pose.position.x, pose.position.y, math.degrees(h), act.steering_applied]
            if towed:
                base.append(math.degrees(math.remainder(h-towed.yaw_rad, math.tau)))
            start = dict(origin=stamp(state), base=base, towing=bool(towed), speed=state.speed_mps,
                         gear=act.engine_gear if act.engine_gear_available else 0,
                         limit=data["vehicle/powertrain"].speed_limit_mps)
        powertrain = data.get("vehicle/powertrain")
        if powertrain is not None:
            limit = round(powertrain.speed_limit_mps, 3) if powertrain.speed_limit_mps > 0 else None
            if not limits or limits[-1][3] != limit:
                limits.append([round(pose.position.x, 3), round(pose.position.y, 3), round(h, 4), limit])
        drive = data.get("drive/state")
        driven.append([round((stamp(state)-start["origin"])*1e-9, 3), round(pose.position.x, 3), round(pose.position.y, 3),
                       round(h, 4), round(state.speed_mps, 3), bool(drive and drive.active)])
    if start is None:
        raise ValueError("이 구간에는 자율주행으로 달린 기록이 없습니다.")
    start["mass"] = mass
    return start, driven, limits


def extract(bag, folder, at, seconds, game, cache, *, margin_m=500.):
    folder.mkdir(parents=True, exist_ok=False)
    route = None
    for _, m in window(bag, ["map/route"], end=at+1):
        route = json.loads(m.data).get("content") or route
    if not route or not route.get("polyline"):
        raise ValueError("이 시각까지 받은 경로가 녹화에 없습니다.")
    start, driven, limits = truck(window(bag, [*TRUCK, POSE, "drive/assist"], at, at+seconds+1))
    around = {TRAFFIC: [], LIGHTS: []}
    for topic, m in window(bag, list(around), at-1, at+seconds+2):
        around[topic].append(m)
    tracks = vehicles(around[TRAFFIC], start["origin"])
    plans, agreement = lights(around[LIGHTS], start["origin"])
    first, last = cut(route, [r[1:4] for r in driven], margin_m)
    source, name = folder/"recorded.route.json", folder.name
    source.write_text(json.dumps(route), encoding="utf8")
    strip = None
    for item in range(first, min(first+2, last)):
        try:
            strip = strips.make(argparse.Namespace(name=name, maps=folder/f"map-{item}", route=source, from_item=item, to_item=last,
                                                   dotnet=strips.DEFAULT_DOTNET, provider=strips.DEFAULT_PROVIDER, game=game,
                                                   sdmap_cache=cache, force=False))
            break
        except RuntimeError as error:
            # 게임 경로에는 출구로 가는 곡선이 없는 교차로가 들어 있을 수 있다. 트럭이 이미 지난 항목이면 뺀다.
            if "no curves from node" not in str(error):
                raise
    if strip is None:
        raise ValueError("트럭이 선 도로를 게임 지도에서 만들지 못했습니다.")
    maps = folder/f"map-{item}"
    strips.objects(argparse.Namespace(maps=maps, strips=name, jobs=1, game=game, dotnet=strips.DEFAULT_DOTNET, force=False))
    strip = json.loads((maps/f"{name}.strip.json").read_text(encoding="utf8"))
    length = min(seconds, math.floor(10*driven[-1][0])/10)
    paths = dict(traffic=folder/"traffic.json", signals=folder/"signals.json")
    paths["traffic"].write_text(json.dumps(dict(source=str(bag), at_s=at, duration_s=length, speed_limits=limits, tracks=tracks),
                                           separators=(",", ":"), allow_nan=False), encoding="utf8")
    paths["signals"].write_text(json.dumps(dict(source=str(bag), plans=plans), indent=1), encoding="utf8")
    (folder/"driven.json").write_text(json.dumps(driven, separators=(",", ":")), encoding="utf8")
    args = ["--start-base", ",".join(f"{v:.6f}" for v in start["base"]), "--map-name", name,
            "--start-speed", f"{start['speed']*3.6:.3f}", "--start-gear", str(start["gear"] if 2 <= start["gear"] <= 13 else 0),
            "--rig", "single-lowered" if start["towing"] else "solo-lowered",
            "--set-speed", "90", "--seconds", f"{length:g}", "--seed", "1", "--no-traffic", "--no-samples", "--no-goal",
            "--overtake", "auto", "--ets2-parity", "--junction-paths", "--turn-conflicts", "--closed-tolls",
            "--recorded-traffic", str(paths["traffic"]), "--signals", str(paths["signals"])]
    if math.isfinite(start["mass"]):
        args += ["--mass-kg", f"{start['mass']:.0f}"]
    if start["limit"] > 0:
        args += ["--start-limit-kmh", f"{start['limit']*3.6:.3f}", "--speed-offset-percent", "9"]
    for key in ("graph", "junctions", "route", "static_world"):
        if strip.get(key):
            args += ["--"+key.replace("_", "-"), strip[key]]
    print(f"{name}: 주변 차 {len({t['id'] for t in tracks})}대, 신호 {len(plans)}개"
          f"{'' if agreement is None else f' (기록과 일치 {agreement:.1%})'}, {length:g}초")
    return dict(name=name, base=name, strip=name, case="recorded", lane=0, route_kind="own", turn="own", overtake="auto",
                seed=1, base_seed=1, args=args, phase=1, dump=False, policy="v3", model=MODEL, neural_args="--v3-hybrid")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--at", type=float, nargs="+", required=True, help="시작 시각, 녹화 시작부터의 초")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--game", default=strips.DEFAULT_GAME)
    parser.add_argument("--sdmap-cache", type=Path, help="전에 만든 도로망 캐시. 생략하면 <폴더>에 새로 만든다.")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    session = args.bag.resolve().parent.name if args.bag.is_dir() else args.bag.stem
    cache = args.sdmap_cache or args.out/"sdmap-cache.bin"
    runs = [extract(args.bag, args.out/f"{session}-{at:g}", at, args.seconds, args.game, cache) for at in args.at]
    (args.out/"plan.json").write_text(json.dumps(dict(runs=runs), indent=1), encoding="utf8")
    print(args.out/"plan.json")


if __name__ == "__main__":
    main()
