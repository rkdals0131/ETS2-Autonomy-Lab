"""실제 주행 주기와 관측을 조립한다. 제어기가 재생할 입력과 채점용 기록을 분리한다."""
import bisect
import collections
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.append(str(Path(__file__).resolve().parents[3]/"tools"))
import recorded_names  # noqa: E402


def write(stream, item):
    stream.write(json.dumps(item, separators=(",", ":"), allow_nan=False)+"\n")


def grids(bag, out, messages):
    """월드 좌표의 근거리 격자와 보존 반경 중심을 가져온다. 격자 셀은 원래 int8 순서다."""
    ego = None
    with (out/"near.bin").open("xb") as f:
        for t, topic, m in messages(bag, "ground_truth/ego/pose perception/occupancy_near"):
            if topic == "ground_truth/ego/pose":
                ego = m.pose.position
                continue
            if ego is None:
                continue
            p, q = m.info.origin.position, m.info.origin.orientation
            h = (t, m.info.width, m.info.height, p.x, p.y, 2*math.atan2(q.z, q.w), m.info.resolution, ego.x, ego.y)
            f.write((json.dumps(h)+"\n").encode("ascii"))
            f.write(np.asarray(m.data, dtype=np.int8).tobytes())


def sampling_clock(turns, debug):
    """주기 시작과 송신을 구분한다. debug.frame_ms는 직전 주기에 걸린 시간이다."""
    sent = np.array([q["sent"] for _, q, *_ in turns], dtype=np.int64)
    capture, epoch_start = sent.copy(), sent.copy()
    epochs = np.array([q["epoch"] for _, q, *_ in turns])
    for e in np.unique(epochs):
        ix = np.flatnonzero(epochs == e)
        seq = [turns[j][1]["seq"] for j in ix]
        elapsed = np.array([debug.get(j, {}).get("t", np.nan) for j in seq])
        work = np.array([debug.get(j+1, {}).get("timing", {}).get("frame_ms", np.nan) for j in seq], dtype=float)
        # frame_ms가 없는 주기는 세션 중앙값을 쓴다. gt_drive_node의 최소 주기 17 ms를 보존한다.
        work[~np.isfinite(work)] = np.nanmedian(work)
        estimate = sent[ix]-np.rint(work*1e6).astype(np.int64)
        grid = np.arange(len(ix), dtype=np.int64)*17_000_000
        latest = np.minimum.accumulate((sent[ix]-grid)[::-1])[::-1]
        capture[ix] = grid+np.minimum(latest, np.maximum.accumulate(estimate-grid))
        origin = round(np.nanmedian(capture[ix]-elapsed*1e9))
        epoch_start[ix] = min(capture[ix[0]], origin)
    return capture, epoch_start


def command_indices(seq, assists, debug):
    times = np.array([c[0] for c in seq])
    when = np.array([t for t, _, _ in assists])
    pos = np.searchsorted(times, when).clip(1, len(times)-1)
    pos -= (abs(times[pos]-when) > abs(times[pos-1]-when)).astype(int)
    # If receipt times collapse two cycles onto one command, only fill
    # the unique monotone assignment between two SDK-confirmed endpoints.
    if np.any(np.diff(pos) <= 0):
        anchors = [i for i, (_, ns, _) in enumerate(assists)
                   if debug.get(seq[pos[i]][1]["seq"], {}).get("stamp_ns") == ns]
        for i, j in zip(anchors, anchors[1:]):
            left, right = seq[pos[i]][1], seq[pos[j]][1]
            if (left["epoch"] == right["epoch"] and
                    right["seq"] - left["seq"] == pos[j] - pos[i] == j - i):
                pos[i+1:j] = np.arange(pos[i]+1, pos[j])
    if np.any(np.diff(pos) <= 0):
        raise ValueError("주행 명령과 assist의 순서가 맞지 않습니다")
    return pos


def intents(m):
    """AI 차마다 계획: 조각 [kind, 길이, item uid, 들어오는 노드, 나가는 노드, 첫 곡선, 끝 곡선]과 예약 [조각, 곡선]."""
    out = []
    for i, front in enumerate(m.id):
        a, b = m.path_first[i], m.slot_first[i]
        parts = [[int(m.path_kind[k]), m.path_length_m[k] if math.isfinite(m.path_length_m[k]) else None, int(m.path_item_uid[k]),
                  int(m.path_node_in[k]), int(m.path_node_out[k]), int(m.path_curve_first[k]), int(m.path_curve_last[k])]
                 for k in range(a, a+m.path_count[i])]
        if parts:
            out.append([int(front), parts, [[int(m.slot_segment[k]), int(m.slot_curve[k])] for k in range(b, b+m.slot_count[i])]])
    return out


def observations(bag, frames, commands, out, messages, stamp):
    """두 주행 기록의 자동 주행 주기를 drive/assist의 SDK 시각에 연결한다."""
    updates, answers, assists, debug = [], [], [], {}
    topics = ("sensors/config map/lane_file/main map/lane_file/left map/lane_file/right map/scene "
              "drive/debug drive/assist planning/neural planning/stop planning/turn_signal planning/activate planning/speed_cap ground_truth/semaphores")
    for t, topic, m in messages(bag, topics):
        if topic == "drive/debug":
            r = recorded_names.debug(json.loads(m.data))
            if "neural" in r:
                debug[r["seq"]] = r
        elif topic == "drive/assist":
            if m.acc_active:
                assists.append((t, stamp(m), m))
        elif topic.startswith("map/"):
            updates.append((t, "map", [topic.split("/")[-1], json.loads(m.data).get("content")]))
        elif topic == "sensors/config":
            updates.append((t, "config", json.loads(m.data)["vehicle"]["wheels"]))
        elif topic == "planning/neural":
            answer = json.loads(m.data)
            if answer.get("kind") == "answer":
                answers.append(answer)
        elif topic == "ground_truth/semaphores":
            if m.available:
                updates.append((t, "signals", [[int(u), int(n), int(s)] for u, n, s in zip(m.prefab_uid, m.number, m.state)]))
        elif topic == "planning/stop":
            updates.append((t, "stop", [m.path_id, m.s if math.isfinite(m.s) else None, m.reason, m.prefab_uid,
                                        m.number, m.other_path_id, m.other_s]))
        else:
            updates.append((t, topic.split("/")[-1], m.data if math.isfinite(m.data) else None))

    if not debug:
        raise ValueError("drive/debug에 신경망의 제어권 정보가 없습니다")
    # assist는 command 직후 같은 주기에 발행된다. 그 시각만 짝짓기에 쓰며 출력값은 비교용 파일에만 쓴다.
    seq = sorted(commands.values(), key=lambda c: c[0])
    pos = command_indices(seq, assists, debug)
    turns = [(seq[p][0], seq[p][1], ns, a) for p, (_, ns, a) in zip(pos, assists)]
    ready = [r["answer_ns"] for r in answers]
    scenes = [r["stamp_ns"] for r in answers]
    delivered = np.searchsorted(ready, [c["sent"] for _, c, _, _ in turns], side="right")-1
    # debug.age_s는 주기에서 마지막으로 수신한 장면의 시각을 ms 단위로 기록한다.
    # spin_some과 송신 사이에 끝난 추론을 너무 일찍 넣지 않도록 이 시각을 상한으로 쓴다.
    # 나머지는 주기 시작 시각까지 도착한 응답을 쓴다. delivered는 송신 시각 기준 대조군이다.
    capture, origin = sampling_clock(turns, debug)
    logged = np.searchsorted(ready, capture, side="right")-1
    ages, mismatch = [], 0
    for j, (_, c, ns, a) in enumerate(turns):
        log = debug.get(c["seq"])
        if not log or log["neural"].get("age_s") is None:
            continue
        if log["stamp_ns"] != ns:
            raise ValueError("명령 번호에 연결된 assist와 debug의 SDK 시각이 다릅니다")
        want = c["sent"]-round(1e9*log["neural"]["age_s"])
        i = bisect.bisect_right(scenes, want)
        nearest = min(range(max(0, i-1), min(i+1, delivered[j]+1)), key=lambda x: abs(scenes[x]-want))
        ages.append(abs(scenes[nearest]-want)/1e6)
        mismatch += int(nearest != delivered[j])
        logged[j] = nearest
    # 한 번 소비한 응답보다 과거의 응답으로 되돌아가지 않는다.
    known = np.array([c["seq"] in debug for _, c, *_ in turns])
    last = np.maximum.accumulate(np.where(known, logged, -1))
    logged = np.maximum(last, np.minimum.accumulate(logged[::-1])[::-1])
    print("주행 제어", len(turns), "debug", len(ages), "장면 시각 최대 오차(ms)", max(ages),
          "완료와 수신 차이", mismatch, flush=True)
    with (out/"answers.jsonl").open("x", encoding="utf8") as f:
        for r in answers:
            write(f, r)
    # 동일한 지도 파일 이름을 재생기에서만 생성한다. bag 안의 경로를 사용하지 않는다.
    j = 0
    paths, seen = {}, set()
    stats = collections.Counter()
    # 차로 검색은 무장 요청 직전에 실행된다. 서비스 호출 시각은 기록되지 않아,
    # 같은 차량에서 armed가 켜지기 직전의 마지막 GT 자세를 사용한다.
    engage, previous_pose = {}, None
    for frame in frames.values():
        if frame.get("armed") and frame["epoch"] not in engage and previous_pose:
            engage[frame["epoch"]] = [previous_pose[k] for k in ("x", "y", "yaw")]
        if "yaw" in frame:
            previous_pose = frame
    traffic = messages(bag, "ground_truth/traffic")
    current = next(traffic)[2]
    previous, planned = None, None
    with (out/"drive.jsonl").open("x", encoding="utf8") as f, (out/"commands.jsonl").open("x", encoding="utf8") as refs:
        for i, (t, c, ns, a) in enumerate(turns):
            while current is not None and stamp(current) < ns:
                previous, current = current, next(traffic, (None, None, None))[2]
            traffic_frame = current if current is not None and stamp(current) == ns else previous
            if not traffic_frame or ns-stamp(traffic_frame) > 200_000_000:
                raise ValueError("해당 제어 주기의 GT 교통 기록이 없습니다")
            if stamp(traffic_frame) != ns:
                stats["previous_traffic"] += 1
            while j < len(updates) and updates[j][0] <= t:
                at, event, value = updates[j]
                if event == "map" and value[0] != "scene":
                    path = (value[1] or {}).get("path_id")
                    paths[value[0]] = path
                    if path:
                        seen.add(path)
                write(f, [event, at, value])
                j += 1
            obs = frames[ns]
            if "hitch" not in obs:
                # 무장 직후 첫 command는 릴레이가 active가 되기 전에 발행될 수 있다.
                obs["trailer"] = "trailer_yaw" in obs
                obs["hitch"] = math.remainder(obs["yaw"]-obs.get("trailer_yaw", obs["yaw"]), math.tau)
                stats["before_active"] += 1
            inputs = {k: obs[k] for k in ("v", "a", "rpm", "x", "y", "z", "yaw", "gear", "display", "applied",
                      "gas", "pedal", "retarder", "limit", "air", "parking", "sm", "tm", "bm", "left", "right",
                      "trailer", "hitch", "job", "ground", "lift")}
            if c["epoch"] in engage:
                inputs["engage"] = engage.pop(c["epoch"])
            m = traffic_frame
            if (now := intents(m)) != planned:
                write(f, ["intents", t, planned := now])
            actors = [[obj, m.x[n], m.y[n], m.yaw[n], m.speed_mps[n], m.length_m[n], m.width_m[n], m.z[n],
                       m.height_m[n], m.towed_by[n], m.accel_mps2[n] if math.isfinite(m.accel_mps2[n]) else None,
                       m.kind[n] in ("parked_vehicle", "parked_trailer")] for n, obj in enumerate(m.id)]
            inputs.update(actors=actors, seq=c["seq"], sent=c["sent"], epoch=c["epoch"], axes=c["axes"],
                          delivered=int(delivered[i]), logged=int(logged[i]), capture=int(capture[i]), start=int(origin[i]))
            write(f, ["tick", t, inputs])
            log = debug.get(c["seq"], {})
            has_map = a.lane_path_id in seen if a.lane_path_id else any(paths.values())
            ref = dict(t=t, u=c, stamp=ns, lane=a.lane_path_id, lateral=a.lateral_offset_m if a.lane_path_id else None,
                       width=a.lane_width_m if a.lane_path_id else None, mode=a.acc_mode, lead=a.lead_id,
                       has_map=has_map, debug=log.get("neural"), stop=log.get("stop", {}).get("reason"),
                       gap=a.lead_gap_m if a.lead_valid else None, a_des=a.accel_target_mps2,
                       winner=log.get("speed", {}).get("lead"), plan=log.get("prediction", {}).get("plan"))
            write(refs, ref)
            stats["ticks"] += 1
    traffic.close()
    grids(bag, out, messages)
    print("관측 조립", stats, flush=True)


def classify(ref, actual):
    # 변경 구간은 명령의 일치 여부를 보지 않고 지도 가용성과 제어기 상태로 정한다.
    if not ref["has_map"]:
        return "missing_map"
    if actual["zone"] is not None:
        return "zone"
    if "vehicle_brake" in (actual["policy"] or {}):
        return "protect"
    if ref["lane"] and abs(ref["lateral"]) > ref["width"]/2:
        return "displaced"
    return "normal"


def summarize(pairs):
    """EPS 전후 단위가 다르므로 정책 조향 목표와 릴레이 명령을 별도 집계한다."""
    from sil_replay import errors
    debug = [(r["debug"], o) for r, o in pairs if r["debug"]]
    direct = [(d, o) for d, o in debug if d["why"] == o["why"] == "drives"]
    why = collections.Counter(d["why"]+" -> "+o["why"] for d, o in debug if d["why"] != o["why"])
    result = dict(n=len(pairs), debug=len(debug), direct=len(direct),
                  reference_direct=sum(d["why"] == "drives" for d, _ in debug), why=why,
                  why_pct=100*(1-sum(why.values())/len(debug)) if debug else None,
                  lane_diff=sum(r["lane"] != o["lane"] for r, o in pairs),
                  mode_diff=sum(r["mode"] != o["mode"] for r, o in pairs),
                  timing_diff=sum(o["delivery_diff"] for _, o in pairs))
    result["target"] = errors(np.array([o["policy"]["steer"]-d["steer"] for d, o in direct]))
    result["request"] = errors(np.array([o["request"]-d["accel"] for d, o in direct]))
    result["a_des"] = errors(np.array([o["a_des"]-r["a_des"] for r, o in pairs]))
    result["changes"] = collections.Counter()
    for channel in ("steer", "throttle", "brake", "ret", "motor"):
        diff = np.array([o[channel]-r["u"][channel] for r, o in pairs], dtype=float)
        result[channel] = errors(diff)
        result["changes"][channel] = int(np.count_nonzero(diff))
    return result


def score(source, simulation):
    groups = collections.defaultdict(list)
    with (source/"commands.jsonl").open(encoding="utf8") as refs, simulation.open(encoding="utf8") as predictions:
        for ref, actual in zip(refs, predictions, strict=True):
            r, o = json.loads(ref), json.loads(actual)
            if o["seq"] != r["u"]["seq"]:
                raise ValueError("비교할 주행 명령 번호가 다릅니다")
            groups[classify(r, o)].append((r, o))
            groups["all"].append((r, o))
    return {k: summarize(rows) for k, rows in groups.items()}


def drive(inputs, out, exe, mode, *, historical=False):
    import subprocess
    import tempfile
    out.mkdir(parents=True, exist_ok=False)
    results = {}
    for source in inputs:
        output = out/(source.name+".jsonl")
        with tempfile.TemporaryDirectory(dir=out) as scratch:
            subprocess.run([exe, source, scratch+"/map", output, mode, *(["--pre-546c216"] if historical else [])], check=True)
        results[source.name] = score(source, output)
        normal = results[source.name].get("normal")
        if not normal:
            continue
        print(source.name, "정상 구간", normal["n"], "게이트 일치(%)", normal["why_pct"],
              "정책 조향 MAE", normal["target"].get("mae"), "가속 요청 MAE", normal["request"].get("mae"), flush=True)
    (out/"comparison.json").write_text(json.dumps(dict(clock=mode, runs=results), indent=2, allow_nan=False),
                                        encoding="utf8")
    return results
