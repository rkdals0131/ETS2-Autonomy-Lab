"""ETS2 MCAP을 읽어 차량 응답과 주행 명령을 재생한다. 사용법은 apps/sim/README.md 참조."""
import argparse
import collections
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

sys.path.append(str(Path(__file__).resolve().parents[3]/"tools"))
import recorded_names  # noqa: E402


def messages(bag, topics, *, period=None):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    names = recorded_names.topics("/ets2/" + topic for topic in topics.split())
    files = sorted(bag.glob("*.mcap")) if bag.is_dir() else [bag]
    start = None
    last = {}
    for file in files:
        with file.open("rb") as f:
            reader = make_reader(f)
            if start is None:
                start = reader.get_summary().statistics.message_start_time
            factory = DecoderFactory()
            decoders = {}
            for schema, channel, message in reader.iter_messages(topics=names):
                k = recorded_names.topic(channel.topic)[6:]
                t = (message.log_time-start)*1e-9
                if period and t-last.get(k, -math.inf) < period.get(k, 0):
                    continue
                last[k] = t
                if channel.id not in decoders:
                    decoders[channel.id] = factory.decoder_for(channel.message_encoding, schema)
                yield t, k, decoders[channel.id](message.data)


def stamp(m):
    s = m.header.stamp
    return s.sec*10**9+s.nanosec


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def command(m):
    return dict(epoch=m.epoch, seq=m.sequence, sent=m.sent_steady_ns, axes=m.axes, steer=m.steering,
                throttle=m.throttle, brake=m.brake, ret=m.retarder_step, motor=m.engine_brake,
                reverse=getattr(m, "gear_reverse_presses", 0), up=getattr(m, "gear_up_presses", 0))


def grades(rows):
    # 차체 피치는 현가장치의 움직임을 포함한다. 실제 위치의 앞뒤 5 m 높이 차로 노면을 근사한다.
    # 후진할 때도 차체 앞이 높은 쪽을 양수로 둔다. 이동이 너무 짧으면 차체 기울기를 쓴다.
    x, y, z, psi, pitch = np.array([[r[k] for k in ("x", "y", "z", "yaw", "pitch")] for r in rows]).T
    s = np.r_[0., np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    l = np.searchsorted(s, s-5)
    h = np.searchsorted(s, s+5, side="right")-1
    dx, dy = x[h]-x[l], y[h]-y[l]
    length = np.hypot(dx, dy)
    sign = np.sign(dx*np.cos(psi)+dy*np.sin(psi))
    return np.where(length >= 1, sign*np.arctan2(z[h]-z[l], length), pitch)


def extract_frames(bag, out):
    """동일 SDK 시각의 상태를 조립하고 릴레이가 수신한 명령 번호로 drive/command를 결합한다."""
    sdk, poses = collections.defaultdict(dict), collections.defaultdict(dict)
    commands, road, job = {}, set(), {}
    topics = ("vehicle/state vehicle/actuation vehicle/powertrain ground_truth/ego/pose ground_truth/trailer/pose "
              "drive/state drive/command drive/assist game/job wheels/state")
    for t, k, m in messages(bag, topics):
        if k == "drive/command":
            commands[m.epoch, m.sequence] = (t, command(m))
            continue
        if k == "drive/assist":
            if m.acc_active:
                road.add(stamp(m))
            continue
        if k == "game/job":
            job = dict(active=m.active, loaded=m.cargo_loaded, kg=m.cargo_mass_kg if m.cargo_loaded else 0,
                       unit=m.cargo_unit_mass_kg if m.cargo_loaded else 0)
            continue
        # 일시정지하면 서로 다른 SDK 프레임이 같은 ROS 시각을 갖는다. 마지막 유효 상태를 보존한다.
        r = sdk[m.sdk_frame] if hasattr(m, "sdk_frame") else poses[stamp(m)]
        if k == "vehicle/state":
            if m.paused:
                continue
            r["stamp"] = stamp(m)
            r.update(t=t, frame=m.sdk_frame, v=m.speed_mps, a=m.acceleration_base_mps2[0],
                     omega=m.angular_velocity_base_radps[2], rpm=m.engine_rpm, job=job,
                     inputs=[m.steering, m.throttle, m.brake])
        elif k == "drive/state":
            r.update(armed=m.armed, active=m.active, epoch=m.epoch, seq=m.sequence, applied=m.steering_applied,
                     sm=m.steering_manual, tm=m.throttle_manual, bm=m.brake_manual)
        elif k == "vehicle/actuation":
            r.update(gear=m.engine_gear, display=m.displayed_gear, gas=m.throttle_applied, pedal=m.brake_applied)
        elif k == "vehicle/powertrain":
            r.update(retarder=m.retarder_step, parking=m.parking_brake, air=m.air_pressure_psi,
                     limit=m.speed_limit_mps if m.speed_limit_mps > 0 else None, left=m.turn_signal_left, right=m.turn_signal_right,
                     lowered=not m.lift_axle_raised, clutch=m.clutch_applied, torque=m.engine_torque_nm,
                     output_nm=m.output_torque_nm)
        elif k == "ground_truth/ego/pose":
            p, q = m.pose.position, m.pose.orientation
            r.update(x=p.x, y=p.y, z=p.z, yaw=yaw(q), pitch=math.asin(2*(q.x*q.z-q.w*q.y)))
        elif k == "ground_truth/trailer/pose":
            r["trailer_yaw"] = yaw(m.pose.orientation)
        elif k == "wheels/state":
            r.update(ground=m.on_ground, lift=getattr(m, "lift", []))
    rows, missing, frames = [], collections.Counter(), {}
    for r in sdk.values():
        if "stamp" not in r:
            if r.get("active"):
                missing["vehicle"] += 1
            continue
        ns = r["stamp"]
        r.update(poses[ns])
        frames[ns] = r
        if not r.get("active"):
            continue
        key = r["epoch"], r["seq"]
        if key not in commands:
            missing["command"] += 1
            continue
        absent = next((name for name in ("v", "gear", "retarder", "yaw") if name not in r), None)
        if absent:
            missing[absent] += 1
            continue
        r["accepted_t"], r["u"] = commands[key]
        r["trailer"] = "trailer_yaw" in r
        r["hitch"] = math.remainder(r["yaw"]-r.get("trailer_yaw", r["yaw"]), math.tau)
        rows.append(r)
    rows.sort(key=lambda r: r["frame"])
    road_epochs = {r["epoch"] for r in rows if r["stamp"] in road}
    partitions = collections.Counter()
    with (out/"frames.jsonl").open("x", encoding="utf8") as f:
        begin = 0
        for end in range(1, len(rows)+1):
            if end < len(rows) and rows[end]["epoch"] == rows[begin]["epoch"]:
                continue
            chunk = rows[begin:end]
            for r, grade in zip(chunk, grades(chunk)):
                r["grade"] = float(grade)
                r["road"] = r["epoch"] in road_epochs
                partitions["yard" if not r["road"] else "single" if r["trailer"] else "solo"] += 1
                f.write(json.dumps(r, separators=(",", ":"), allow_nan=False)+"\n")
            begin = end
    print(bag, "활성 프레임", partitions, "결합 누락", missing, flush=True)
    (out/"source.json").write_text(json.dumps(dict(bag=str(bag), active=partitions, missing=missing),
                                               indent=2, ensure_ascii=False), encoding="utf8")

    return frames, commands


FIELDS = ("applied", "omega", "hitch", "v", "a", "gear", "rpm")


def plant_data(frames, predictions):
    """각 구간의 초기화 프레임은 오차에 산입하지 않는다. 명령 분류는 해당 적분에 쓰인 입력 기준이다."""
    with frames.open(encoding="utf8") as f:
        rows = [json.loads(line) for line in f]
    pred = np.genfromtxt(predictions, names=True, delimiter=",", dtype=None, encoding="utf8")
    source = {r["stamp"]: i for i, r in enumerate(rows)}
    indices = [source[s] for s in pred["stamp"]]
    data = {k: pred[k] for k in pred.dtype.names}
    for k in (*FIELDS, "road", "trailer", "t", "grade", "pitch", "gas", "pedal", "clutch", "torque", "output_nm", "epoch"):
        data[k] = np.array([rows[i][k] for i in indices])
    return data


def subsets(d):
    road, trailer = d["road"], d["trailer"]
    yield "all", np.ones(len(road), dtype=bool)
    yield "road", road
    yield "yard", ~road
    yield "solo", road & ~trailer
    yield "single", road & trailer
    yield "end", d["elapsed"] >= 3.-1./120
    speed = np.abs(d["v"])*3.6
    brake, gas = d["brake"], d["throttle"]
    for lo, hi in ((0, 15), (15, 30), (30, 60), (60, 90)):
        yield f"road_{lo}_{hi}", road & (d["v"] >= 0) & (speed >= lo) & (speed < hi)
    yield "road_90_plus", road & (d["v"] >= 25)
    yield "road_service", road & (brake > .05)
    yield "road_deceleration", road & (d["a"] < -.5)
    yield "road_turn", road & (np.abs(d["omega"]) > np.deg2rad(3))
    aux = (d["ret"] > 0) | (d["motor"] != 0)
    for name, mask in (("low", speed <= 15), ("mid", (speed >= 20) & (speed <= 60))):
        for scope, within in (("", True), ("road_", road)):
            band = mask & within
            yield scope+name, band
            for action, where in (("throttle", (gas > .0001) & (brake < .001)),
                                  ("micro", (brake >= .001) & (brake <= .05)), ("service", brake > .05),
                                  ("retarder", (brake < .001) & (gas <= .0001) & aux),
                                  ("coast", (brake < .001) & (gas <= .0001) & ~aux)):
                yield scope+name+"_"+action, band & where


def errors(diff):
    if not len(diff):
        return {"n": 0}
    return dict(n=len(diff), rmse=float(np.sqrt(np.mean(diff**2))), p95=float(np.percentile(abs(diff), 95)),
                mae=float(np.mean(abs(diff))), bias=float(np.mean(diff)))


def plant_stats(d):
    result = {}
    for group, mask in subsets(d):
        summary = {}
        for mode in ("step", "roll"):
            summary[mode] = {}
            for k in FIELDS:
                use = mask & d["trailer"] if k == "hitch" else mask
                summary[mode][k] = errors(d[mode+"_"+k][use]-d[k][use])
        summary["roll"]["sdk"] = errors(d["roll_sdk"][mask]-d["a"][mask])
        if mask.any():
            summary["roll"]["gear_match_pct"] = float(100*np.mean(d["roll_gear"][mask] == d["gear"][mask]))
        result[group] = summary
    return result


def plant(inputs, out, exe):
    out.mkdir(parents=True, exist_ok=False)
    data, summary = [], {}
    for source in inputs:
        frames, output = source/"frames.jsonl", out/(source.name+".csv")
        if frames.stat().st_size == 0:
            print(source, "활성 프레임 없음, 차량 재생에서 제외")
            continue
        subprocess.run([exe, frames, output], check=True)
        d = plant_data(frames, output)
        summary[source.name] = plant_stats(d)
        data.append(d)
    if not data:
        raise ValueError("차량 재생에 사용할 활성 프레임이 없습니다.")
    summary["total"] = plant_stats({k: np.concatenate([d[k] for d in data]) for k in data[0]})
    (out/"plant.json").write_text(json.dumps(summary, indent=2, allow_nan=False), encoding="utf8")
    print("3초 구간 RMSE", *FIELDS)
    for name, stats in summary.items():
        print(name, *(round(stats["all"]["roll"][k]["rmse"], 5) for k in FIELDS))
    return summary


def extract_recording(task):
    from replay_drive import observations
    bag, output = task
    output.mkdir()
    frames, commands = extract_frames(bag, output)
    observations(bag, frames, commands, output, messages, stamp)


def regression(plant_exe, drive_exe):
    """두 실제 기록에서 차량의 3초 응답과 정상 직접 제어의 판단·목표가 실측 허용 오차를 지키는지 검사한다."""
    from concurrent.futures import ProcessPoolExecutor
    import tempfile
    from replay_drive import drive

    repo = Path(__file__).resolve().parents[3]
    bags = [repo/"bridge"/"recordings"/name/"bag" for name in
            ("20261217-023144-f3305dad", "20261217-033429-7f617e6d")]
    if not all((bag/"bag_0.mcap").is_file() for bag in bags):
        print("재생에 필요한 두 MCAP이 없습니다.")
        raise SystemExit(77)
    root = repo/"apps"/"sim"/"out"
    root.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        folder = Path(tmp)
        inputs = [folder/bag.parent.name for bag in bags]
        with ProcessPoolExecutor(max_workers=2) as workers:
            list(workers.map(extract_recording, zip(bags, inputs)))
        scores = plant(inputs, folder/"plant", plant_exe)
        # 8362be9의 같은 두 기록에서 측정한 3초 구간 가속도 MAE. 두 종류 모두 감소해야 한다.
        for key, before in (("low_throttle", .2055004), ("low_micro", .3260715)):
            error = scores["total"][key]["roll"]["a"]["mae"]
            print(key, before, "->", error)
            if not error < before:
                raise AssertionError(key)
        for source in inputs:
            rollout = scores[source.name]["all"]["roll"]
            for field, limit in (("applied", .03), ("omega", .05), ("hitch", .05), ("v", .8)):
                if not rollout[field]["rmse"] <= limit:
                    raise AssertionError((source.name, field, rollout[field]))
        # 수신 시각 복원에 쓰는 debug.age_s를 쓰지 않아도 직접 제어가 같은 판단과 목표를 내야 한다.
        results = drive(inputs, folder/"control", drive_exe, "delivered")
        for source, score in results.items():
            normal = score["normal"]
            if not (normal["why_pct"] >= 99 and normal["target"]["mae"] <= .005 and normal["request"]["mae"] <= .05):
                raise AssertionError((source, normal))


def service_us(stamp_ns, answer_ns, previous_ns):
    """The virtual worker already queues behind the previous answer."""
    duration = answer_ns-max(stamp_ns, previous_ns)
    if duration < 0:
        raise ValueError("Policy timestamps are out of order")
    return round(duration/1000)


def policy_audit(bag, policy):
    """Join each decision once to the last drive state at receipt, not to a future actuator command."""
    import gzip

    states = {}
    times = []
    fines = None
    latest = None
    for t, topic, msg in messages(bag, "drive/state planning/neural game/events"):
        if topic == "game/events":
            event = json.loads(msg.data)
            if fines is None:
                fines = set()
            if event.get("id") == "player.fined":
                fines.add((event["frame_id"], event["seq"]))
            continue
        if topic == "drive/state":
            latest = t, msg.armed, msg.active
            continue
        answer = json.loads(msg.data)
        if answer.get("kind") != "answer" or answer.get("policy_log") != policy.name:
            continue
        # Beyond a full 10 Hz policy period the session may have changed.
        status = "unknown"
        if latest and t-latest[0] <= .1:
            status = ("active" if latest[2] else "armed") if latest[1] else "disarmed"
        step = answer["policy_step"]
        if step not in states:
            states[step] = status, answer["branch"], answer["choice"]
            if "answer_ns" in answer and "stamp_ns" in answer:
                times.append((step, answer["stamp_ns"], answer["answer_ns"]))
    if not states:
        raise ValueError(f"No /ets2/planning/neural answers for {policy.name}")
    counts = collections.defaultdict(lambda: dict(answers=0, all_zero=0, drivable_all=0, drivable_above_90_kmh=0))
    with gzip.open(policy, "rt", encoding="utf8") as stream:
        for line in stream:
            row = json.loads(line)
            status, branch, choice = states.pop(row["policy_step"], ("not_received", row["branch"], row["choice"]))
            if (branch, choice) != (row["branch"], row["choice"]):
                raise ValueError("Bag and policy decision disagree")
            count = counts[status]
            count["answers"] += 1
            if choice < 0:
                count["all_zero"] += 1
                if row["zero_mask"] and all(bit & 2 for bit in row["zero_mask"]):
                    count["drivable_all"] += 1
                    count["drivable_above_90_kmh"] += row["corridor_meta"][3]*3.6 > 90
    if states:
        raise ValueError("Missing policy decisions in log")
    timing = None
    if times:
        # A missing answer must not make the entire wait look like processing time.
        times.sort()
        service = [service_us(s, end, previous)/1000
                   for (i, _, previous), (j, s, end) in zip(times, times[1:]) if i+1 == j]
        elapsed = np.array([(end-s)*1e-6 for _, s, end in times])
        timing = dict(answers=len(times), latency_p99_ms=float(np.percentile(elapsed, 99)),
                      over_300_ms=int((elapsed > 300).sum()), consecutive_pairs=len(service),
                      service_p99_ms=float(np.percentile(service, 99)) if service else None)
    return dict(policy_at_receipt=dict(counts), policy_timing=timing,
                game_fine=None if fines is None else len(fines))


def event_comparison(logs, episodes, policy=()):
    """Separate unmeasured old summaries from zero entries in an instrumented run."""
    from catalog.development import development
    if not all(development(p.resolve()) for p in (logs, *episodes, *policy)):
        raise ValueError("Expected development logs and summaries")
    drive, planner, follow = [(logs/(key+".log")).read_text(encoding="utf8").splitlines()
                              for key in ("drive", "planner", "follow")]
    drive = [recorded_names.drive_line(s) for s in drive]

    def entries(active):
        return sum(on and not prev for on, prev in zip(active, [False]+active))

    updates = []
    for line in follow:
        message = line.partition(" ")[2].strip()
        if message.startswith("{"):
            update = json.loads(message)
            if "revision" in update:
                updates.append(update)
    game = dict(lane_file_other_path=sum("Lane file belongs to another path" in s for s in drive),
                wide_turn=entries(["wide_turn=none" not in s for s in drive if "wide_turn=" in s]),
                route_lane_mismatch=entries([any(e["type"] == "route_lane_mismatch" for e in u.get("route_events") or [])
                                             for u in updates]) if updates else None,
                barrier=entries(["Stop in force: barrier" in s for s in planner if "Stop in force:" in s]),
                activate_presses=sum("Activate press " in s for s in drive))
    for why in ("acc_emergency", "obstacle_stop", "stale"):
        game[why] = sum("Neural policy does not drive: "+why in s for s in drive)
    sil = collections.Counter()
    runs = 0
    terminations = 0
    for path in episodes:
        with path.open(encoding="utf8") as stream:
            for line in stream:
                episode = json.loads(line)
                if "drive_events" not in episode:
                    raise ValueError(f"{path} predates drive_events; replay before comparison")
                sil.update(episode["drive_events"])
                sil["activate_presses"] += episode.get("toll", {}).get("activate_presses", 0)
                if episode.get("end_reason"):
                    terminations += 1
                    sil["left_strip"] += episode["end_reason"] == "left_strip"
                runs += 1
    if not runs:
        raise ValueError("No simulation episodes")
    result = dict(runs=runs, game=game, sil={key: sil[key] for key in game},
                  missing_in_sil=[key for key, value in game.items() if value and not sil[key]])
    # A strip ending is a simulator outcome. Fines are issued only by the game.
    result["sil"]["left_strip"] = sil["left_strip"] if terminations == runs else None
    game.update(left_strip=None, game_fine=None)
    result["sil"]["game_fine"] = None
    if policy:
        audit = policy_audit(*policy)
        game["game_fine"] = audit.pop("game_fine")
        result.update(audit)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    events = actions.add_parser("events", help="실게임 로그와 개발용 episodes.jsonl의 사건 진입 횟수를 대조한다")
    events.add_argument("logs", type=Path)
    events.add_argument("episodes", nargs="+", type=Path)
    events.add_argument("--policy", nargs=2, metavar=("BAG", "LOG.gz"), type=Path, default=(),
                        help="저장된 정책 답변을 수신 당시 주행 상태별로 구분한다")
    extract = actions.add_parser("extract")
    extract.add_argument("bag", type=Path)
    extract.add_argument("out", type=Path)
    extract.add_argument("--drive", action="store_true", help="DriveCore 재생용 관측과 별도 정답을 추출한다")
    power = actions.add_parser("plant")
    power.add_argument("inputs", type=Path, nargs="+")
    power.add_argument("--out", type=Path, required=True)
    power.add_argument("--exe", type=Path, default=Path(__file__).resolve().parents[1]/"build"/"plant_replay")
    driver = actions.add_parser("drive")
    driver.add_argument("inputs", type=Path, nargs="+")
    driver.add_argument("--out", type=Path, required=True)
    driver.add_argument("--exe", type=Path, default=Path(__file__).resolve().parents[1]/"build"/"drive_replay")
    driver.add_argument("--pre-546c216", action="store_true", help="이전 Python policy의 차로 재탐색 규칙을 대조할 때만 사용")
    driver.add_argument("--clock", choices=("logged", "delivered"), default="logged")
    test = actions.add_parser("regression")
    test.add_argument("plant_exe", type=Path)
    test.add_argument("drive_exe", type=Path)
    args = parser.parse_args()
    if args.action == "events":
        print(json.dumps(event_comparison(args.logs, args.episodes, args.policy), indent=2))
    if args.action == "regression":
        regression(args.plant_exe, args.drive_exe)
    if args.action == "drive":
        from replay_drive import drive
        drive(args.inputs, args.out, args.exe, args.clock, historical=args.pre_546c216)
    if args.action == "plant":
        plant(args.inputs, args.out, args.exe)
    if args.action == "extract":
        args.out.parent.mkdir(parents=True, exist_ok=True)
        if args.drive:
            extract_recording((args.bag, args.out))
        else:
            args.out.mkdir()
            extract_frames(args.bag, args.out)


if __name__ == "__main__":
    main()
