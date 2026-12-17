"""Replay only externally screened ETS2 recordings. All coordinates are ROS world metres."""
import argparse
from collections import Counter
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

import city_strips
import map_sanity
import sil_replay

ROOT = city_strips.ROOT
sys.path.insert(0, str(ROOT/"apps/sim"))
from viewer import replay


SEALED = ("s56-lyon", "s57-reims", "s63-stuttgart", "s68-hamburg", "s68-leipzig", "maps-dec13/game-13")


def sealed_extents():
    """Coordinate screening only. Do not instantiate scenarios or evaluate sealed routes."""
    areas = {}
    for key in SEALED:
        path = key if "/" in key else f"maps-{key.split('-')[0]}/{key}"
        lanes = json.loads((ROOT/f"apps/sim/out/{path}.json").read_text(encoding="utf8"))["lanes"]
        x, y = zip(*((p[0], p[1]) for l in lanes for p in l["points"]))
        r = max(l["width_m"] for l in lanes)/2
        areas[key] = [min(x)-r, min(y)-r, max(x)+r, max(y)+r]
    return areas


def locate(bag, areas):
    """Stop on possible overlap with a 150 m buffer. Never save excluded tracks."""
    x = y = math.inf
    X = Y = -math.inf
    for _, _, msg in sil_replay.messages(bag, "ground_truth/ego/pose"):
        p = msg.pose.position
        if not math.isfinite(p.x+p.y):
            return None
        x, y, X, Y = min(x,p.x), min(y,p.y), max(X,p.x), max(Y,p.y)
        for a,b,c,d in areas.values():
            if x-150 <= c and X+150 >= a and y-150 <= d and Y+150 >= b:
                return "exclude"
    return "allow" if x <= X else None


def screening(index, name):
    """The external extent must include the extracted map corridor, not just trip endpoints."""
    decisions = index.get("decisions", {})
    if name in decisions:
        if decisions[name] == "exclude":
            return "excluded"
        if decisions[name] != "allow":
            return "unknown"
        if "sealed" not in index and "extents" not in index:
            return "eligible"
    elif "decisions" in index:
        return "unknown"
    areas = index.get("sealed", {})
    extent = index.get("extents", {}).get(name)
    if not extent or set(areas) != set(SEALED):
        return "unknown"
    for box in [extent, *areas.values()]:
        if (len(box) != 4 or not all(map(math.isfinite, box))
                or box[0] >= box[2] or box[1] >= box[3]):
            return "unknown"
    x, y, X, Y = extent
    for a, b, c, d in areas.values():
        if x <= c and X >= a and y <= d and Y >= b:
            return "excluded"
    return "eligible"


def inventory(bag):
    from mcap.reader import make_reader
    topics = Counter()
    starts, ends = [], []
    for part in sorted(bag.glob("*.mcap")):
        with part.open("rb") as f:
            s = make_reader(f).get_summary()
            starts.append(s.statistics.message_start_time)
            ends.append(s.statistics.message_end_time)
            for i, n in s.statistics.channel_message_counts.items():
                topics[s.channels[i].topic.removeprefix("/ets2/")] += n
    groups = ["ground_truth/ego/pose",
              "vehicle/state drive/state drive/command vehicle/actuation vehicle/powertrain",
              "map/lane_file/main", "planning/mppi", "ground_truth/traffic ground_truth/semaphores"]
    return dict(seconds=(max(ends)-min(starts))*1e-9, topics=topics,
                inputs=[all(topics[k] for k in group.split()) for group in groups],
                cargo_recorded=bool(topics["game/job"]))


def anchors(trace):
    result = [trace[0][:3]]
    for point in trace[1:-1]:
        if math.dist(point[:2], result[-1][:2]) >= 50:
            result.append(point[:3])
    if math.dist(trace[-1][:2], result[-1][:2]) > 1:
        result.append(trace[-1][:3])
    return result


def segment_key(version, points):
    return hashlib.sha256(json.dumps([version, points], allow_nan=False).encode()).hexdigest()


def segment(trace, game, sd, cache, *, bag=None, row=None):
    """Reuse the installed provider's version and DLC key and emit its C1 graph."""
    base = [str(city_strips.DEFAULT_DOTNET), str(city_strips.DEFAULT_PROVIDER), "--game", game]
    version = city_strips.run(base + ["--segment-key", "1"]).strip()
    points = anchors(trace)
    folder = cache/segment_key(version, points)
    folder.mkdir(parents=True, exist_ok=True)
    strip = folder/"trace.strip.json"
    poses, route = folder/"poses.json", folder/"source.json"
    if not poses.exists():
        poses.write_text(json.dumps(points), encoding="utf8")
    if bag is not None:
        row["area"] = str(folder/"area-signals.json")
        row["local"] = local_map(bag, folder, game)
    if not strip.exists():
        city_strips.run(base + ["--sdmap-cache", str(sd), "--trace-route", str(poses), "--out", str(route)])
        city_strips.make(argparse.Namespace(maps=folder, route=str(route), name="trace",
                         provider=base[1], dotnet=base[0], game=game, sdmap_cache=sd,
                         from_item=0, to_item=None, force=True))
    x, y, yaw, speed = trace[0][:4]
    args = ["--graph", str(folder/"trace.json"), "--route", str(folder/"trace.route.json"),
            "--start", f"{x},{y},{math.degrees(yaw)}", "--start-speed", str(speed*3.6)]
    if (folder/"trace.junctions.json").exists():
        args += ["--junctions", str(folder/"trace.junctions.json")]
    row = dict(name=folder.name, args=args)
    check = map_sanity.check_run(row)
    graph = map_sanity.load(folder/"trace.json")
    return dict(scenario=row, sanity=check, **coverage(graph, check.get("start_lane"), trace))


def coverage(graph, start, trace):
    """Distance inside a drivable lane connected to spawn. Reject opposite carriageways."""
    lanes = {l["id"]: l for l in graph["lanes"]}
    cells = {}
    for uid in map_sanity.reachable(lanes, start):
        lane = lanes[uid]
        for a, b in zip(lane["points"], lane["points"][1:]):
            r = lane["width_m"]/2
            bounds = [range(math.floor((min(u,v)-r)/20), math.floor((max(u,v)+r)/20)+1)
                      for u, v in zip(a[:2], b[:2])]
            for i in bounds[0]:
                for j in bounds[1]:
                    cells.setdefault((i,j), []).append((a,b,r))
    total = covered = 0.
    for p, q in zip(trace, trace[1:]):
        ds = math.dist(p[:2], q[:2])
        if ds > 100:
            continue
        total += ds
        x, y = (p[0]+q[0])/2, (p[1]+q[1])/2
        for a, b, r in cells.get((math.floor(x/20), math.floor(y/20)), ()):
            d, _, h = map_sanity.project((x,y), (a,b))
            if d <= r and abs(math.remainder(math.radians(h)-p[2], math.tau)) < math.pi/3:
                covered += ds
                break
    return dict(distance_m=total, connected_m=covered, fraction=covered/total if total else None)


def endpoints(data):
    """Nearest observed endpoint within 50 ms, once per uninterrupted rollout."""
    elapsed = data["elapsed"]
    starts = np.r_[0, np.flatnonzero(np.diff(elapsed) <= 0)+1]
    result, marks = {}, {}
    for horizon in (1, 3, 5, 8):
        indices = []
        for start, end in zip(starts, [*starts[1:], len(elapsed)]):
            i = start + int(np.argmin(abs(elapsed[start:end]-horizon)))
            if abs(elapsed[i]-horizon) <= .05:
                indices.append((start, i))
        for lo, hi in ((0, 15), (15, 60), (60, math.inf)):
            ix = np.array([i for j, i in indices if lo <= abs(data["v"][j])*3.6 < hi], int)
            metrics = {}
            for field in sil_replay.FIELDS[:5]:
                use = ix[data["trailer"][ix]] if field == "hitch" else ix
                diff = data["roll_"+field][use]-data[field][use]
                if field == "hitch":
                    diff = np.arctan2(np.sin(diff), np.cos(diff))
                if len(use):
                    metrics[field] = sil_replay.errors(diff)
                    if not diff.any():
                        continue
                    peak = int(np.argmax(abs(diff)))
                    marks.setdefault(int(use[peak]), []).append([horizon, field, float(diff[peak])])
            result[f"{horizon}s/{lo}+ kmh"] = metrics
    return result, marks


def response(bag, out, row):
    frames_by_stamp, commands = sil_replay.extract_frames(bag, out)
    if row["inputs"][2] and row["inputs"][3] and row["topics"]["drive/debug"]:
        import replay_drive
        try:
            replay_drive.observations(bag, frames_by_stamp, commands, out,
                                      sil_replay.messages, sil_replay.stamp)
            scores = replay_drive.drive([out], out/"control", ROOT/"apps/sim/build/drive_replay.exe", "delivered")
            row["recorded_control"] = scores[out.name]
        except Exception as exc:
            row["control_error"] = str(exc)
    del frames_by_stamp, commands
    frames, csv = out/"frames.jsonl", out/"rollout.csv"
    if not frames.stat().st_size:
        return None
    subprocess.run([ROOT/"apps/sim/build/plant_replay.exe", frames, csv, "8"], check=True)
    data = sil_replay.plant_data(frames, csv)
    stats, marks = endpoints(data)
    if not any(stats.values()):
        return None
    selected = {data["stamp"][i]: v for i, v in marks.items()}
    history, previous = [], {}
    distance = 0.
    with frames.open(encoding="utf8") as f, (out/"plant.b3").open("xb") as dest:
        for line in f:
            row = json.loads(line)
            x, y, h = row["x"], row["y"], row["yaw"]
            if history:
                distance += math.dist(history[-1], (x,y))
            history = history[-74:] + [(x,y)]
            if row["stamp"] not in selected and row["t"]-previous.get(0, {}).get("t", -1) < .1:
                continue
            c, s = math.cos(h), math.sin(h)
            frame = dict(name=out.name, t=row["t"], v=row["v"], a=row["a"], applied=row["applied"],
                         distance=distance, lights=[], boxes=[], legacy=True, stop=-1,
                         emergencies=0, red=0, lever=int(row["right"])-int(row["left"]),
                         history=[[(u-x)*c+(v-y)*s, (v-y)*c-(u-x)*s] for u,v in history],
                         plant_error=selected.get(row["stamp"]))
            replay.append(dest, [frame], previous)
    return stats


def traffic_samples(actors):
    """Straight following only. Each row is (id, x, y, yaw, speed, length, acceleration)."""
    for uid, x, y, h, v, length, acc in actors:
        if v < 1:
            continue
        c, s = math.cos(h), math.sin(h)
        ahead = []
        for other, u, w, angle, speed, size, _ in actors:
            if uid == other or math.cos(h-angle) < .965:
                continue
            dx, dy = u-x, w-y
            gap = c*dx+s*dy-(length+size)/2
            if 0 < gap < 100 and abs(c*dy-s*dx) < 1.75:
                ahead.append((gap, speed))
        if ahead:
            gap, speed = min(ahead)
            yield gap, gap/v, acc, (gap/(v-speed) if v > speed else math.inf)


def trajectory(bag):
    trace, gaps, thw, braking, risks = [], [], [], [], []
    v = 0.
    last = -1.
    lever = old = 0
    pose = trial = None
    results = Counter()
    events = []
    for t, topic, m in sil_replay.messages(bag, "vehicle/state vehicle/powertrain ground_truth/ego/pose ground_truth/traffic",
            period={"vehicle/state":.1, "vehicle/powertrain":.05, "ground_truth/traffic":.2}):
        if topic == "vehicle/state":
            v = m.speed_mps
        elif topic == "vehicle/powertrain":
            lever = int(m.turn_signal_right)-int(m.turn_signal_left)
        elif topic == "ground_truth/ego/pose":
            pose = (m.pose.position.x, m.pose.position.y, sil_replay.yaw(m.pose.orientation), v)
            if not trace or math.dist(trace[-1][:2], pose[:2]) >= 1:
                trace.append(pose)
        elif m.available and pose and t-last >= .2:
            last = t
            actors = [(uid, m.x[i], m.y[i], m.yaw[i], m.speed_mps[i], m.length_m[i],
                       m.accel_mps2[i] if i < len(m.accel_mps2) else math.nan)
                      for i,uid in enumerate(m.id) if not (i < len(m.towed_by) and m.towed_by[i])]
            x, y, h, _ = pose
            c, s = math.cos(h), math.sin(h)
            if lever and lever != old and trial is None:
                rear = []
                for uid, u, w, angle, speed, *_ in actors:
                    back = c*(x-u)+s*(y-w)
                    lateral = lever*(s*(u-x)-c*(w-y))
                    if 0 < back < 50 and 2.5 < lateral < 5.5 and math.cos(h-angle) > .965 and speed > 1:
                        rear.append((back, uid, speed))
                if rear:
                    _, uid, speed = min(rear)
                    trial = t, uid, speed, dict(t=t, pose=pose, lever=lever, rear=next(a[:6] for a in actors if a[0] == uid))
            old = lever
            if trial and t-trial[0] >= 2:
                after = next((a[4] for a in actors if a[0] == trial[1]), None)
                if after is None or t-trial[0] > 2.5:
                    results["lost"] += 1
                else:
                    events.append(dict(trial[3], after=after, dt=t-trial[0]))
                    results["slowed" if trial[2]-after >= 1 else "other"] += 1
                trial = None
            for gap, headway, a, ttc in traffic_samples(actors):
                gaps.append(gap)
                thw.append(headway)
                if math.isfinite(a) and a < 0:
                    braking.append(a)
                if ttc < 1.5:
                    risks.append([t, gap, ttc])
    return trace, dict(gap_m=distribution(gaps), thw_s=distribution(thw), decel=distribution(braking),
                       hard_samples=sum(a < -3 for a in braking), ttc_under_1_5=risks, rear_2s=results, rear_events=events)


def local_map(bag, folder, game):
    """Independent area coverage, including off-route roads. Never treat it as route completion."""
    path = folder/"area-signals.json"
    poses = folder/"poses.json"
    if not path.exists():
        x, y, _ = json.loads(poses.read_text())[0]
        city_strips.run([str(city_strips.DEFAULT_DOTNET), str(city_strips.DEFAULT_PROVIDER), "--game", game,
                         "--export-lane-graph", "--trace-area", str(poses), "--from", f"{x},{y},0", "--out", str(path)])
    graph = map_sanity.load(path)
    cells, lights = {}, {}
    for lane in graph["lanes"]:
        if lane.get("player_blocked") or lane.get("small_vehicles_only"):
            continue
        pts = lane["points"]
        for a, b in zip(pts, pts[1:]):
            if a[:2] == b[:2]:
                continue
            h = math.atan2(b[1]-a[1], b[0]-a[0])
            for i in range(math.floor((min(a[0],b[0])-4)/10), math.floor((max(a[0],b[0])+4)/10)+1):
                for j in range(math.floor((min(a[1],b[1])-4)/10), math.floor((max(a[1],b[1])+4)/10)+1):
                    cells.setdefault((i,j), []).append((a,b,h,lane))
        for event in lane.get("semaphores", []):
            if event["type"] == "traffic_light" and len(pts) >= 2:
                key = (int(event["prefab"],16), event["semaphore"])
                lights.setdefault(key, []).append(city_strips._at(pts, city_strips._cum(pts), event["s"]))

    def nearest(p, h):
        best, match = 4., None
        for a,b,angle,lane in cells.get((math.floor(p[0]/10), math.floor(p[1]/10)), ()):
            if math.cos(h-angle) < .707:
                continue
            d, _, _ = map_sanity.project(p, (a,b))
            if d < best:
                best, match = d, lane
        return best, match

    previous = None
    total = inside = jumps = 0.
    rank = Counter()
    offsets, decel, delay = [], [], []
    states, queues, green = {}, {}, {}
    matched_signals = set()
    answers = Counter()
    topics = "ground_truth/ego/pose map/lane_file/main ground_truth/semaphores planning/mppi"
    if lights:
        topics += " ground_truth/traffic"
    for t, topic, m in sil_replay.messages(bag, topics, period={"ground_truth/ego/pose":.1,
                "ground_truth/traffic":.2, "ground_truth/semaphores":.1}):
        if topic == "ground_truth/ego/pose":
            p = m.pose.position
            xy = (p.x,p.y)
            if previous:
                ds = math.dist(previous, xy)
                # A discontinuity at a reload is not distance travelled.
                if ds > 100:
                    jumps += ds
                    previous = xy
                    continue
                total += ds
                if ds:
                    d, lane = nearest(xy, sil_replay.yaw(m.pose.orientation))
                    if lane and d <= lane["width_m"]/2:
                        inside += ds
            previous = xy
        elif topic == "map/lane_file/main":
            lane = json.loads(m.data).get("content") or {}
            points = lane.get("points", [])
            # Sample each received patch once per ~15 m. Rank is defined on roads only.
            for i in range(0, len(points)-1, 10):
                p, q = points[i:i+2]
                d, target = nearest(p, math.atan2(q[1]-p[1], q[0]-p[0]))
                if not target or target["kind"] != "road":
                    continue
                if "lane_rank" in lane:
                    rank["same" if lane["lane_rank"] == target["rank"] else "different"] += 1
                if "lane_width_m" in lane:
                    offsets.append(100*max(d, abs(lane["lane_width_m"]-target["width_m"])/2))
        elif topic == "planning/mppi":
            a = json.loads(m.data)
            if a.get("kind") == "answer":
                answers["choice" if "choice" in a else "no_choice"] += 1
        elif topic == "ground_truth/semaphores" and m.available:
            visible = set(zip(m.prefab_uid, m.number))
            states = {k:v for k,v in states.items() if k in visible}
            for key, state in zip(zip(m.prefab_uid, m.number), m.state):
                if key not in lights:
                    continue
                if state == 8 and states.get(key) in (2,4) and key in queues:
                    when, uid = queues.pop(key)
                    if t-when < .5:
                        green[key] = t, uid
                matched_signals.add(key)
                states[key] = state
        elif topic == "ground_truth/traffic" and m.available:
            speeds = dict(zip(m.id,m.speed_mps))
            for key, (start, uid) in list(green.items()):
                if uid not in speeds or t-start > 10:
                    del green[key]
                elif speeds[uid] > .5:
                    delay.append(t-start)
                    del green[key]
            for key in states:
                curves = lights[key]
                if states.get(key) not in (2,4):
                    continue
                stopped = []
                for (x,y,*_), h in curves:
                    c, s = math.cos(h), math.sin(h)
                    for i, uid in enumerate(m.id):
                        dx, dy = x-m.x[i], y-m.y[i]
                        gap = c*dx+s*dy-m.length_m[i]/2
                        if (-2 <= gap <= 40 and abs(c*dy-s*dx)<1.75 and math.cos(m.yaw[i]-h)>.94):
                            if m.speed_mps[i] < .2 and gap < 12:
                                stopped.append((gap, uid))
                            elif i < len(m.accel_mps2) and m.accel_mps2[i] < 0:
                                decel.append(m.accel_mps2[i])
                if stopped:
                    queues[key] = t, min(stopped)[1]
    return dict(distance_m=total, jump_m=jumps, inside_m=inside, road_rank=rank, map_samples=len(offsets),
                lane_side_mae_cm=float(np.mean(offsets)) if offsets else None,
                lane_side_p95_cm=float(np.percentile(offsets,95)) if offsets else None,
                matched_signals=len(matched_signals), approach_decel=distribution(decel), green_delay=distribution(delay), answers=answers)


def distribution(values):
    return dict(n=len(values), p05_p50_p95=np.percentile(values, [5,50,95]).tolist() if values else [])


def aggregate(rows):
    """Pool endpoint squared errors by sample count; do not average per-drive RMSEs."""
    results = list(rows.values())
    areas = [r["local"] for r in results if "local" in r]
    distance = sum(a["distance_m"] for a in areas)
    inside = sum(a["inside_m"] for a in areas)
    ranks = sum((Counter(a["road_rank"]) for a in areas), Counter())
    answers = sum((Counter(a["answers"]) for a in areas), Counter())
    responses = [r["response"] for r in results if r.get("response")]
    pooled = {}
    for band in sorted({k for response in responses for k in response}):
        values = pooled[band] = {}
        for field in sil_replay.FIELDS[:5]:
            measured = [d[band][field] for d in responses if field in d.get(band, {})]
            n = sum(v["n"] for v in measured)
            if n:
                values[field] = dict(n=n, rmse=math.sqrt(sum(v["rmse"]**2*v["n"] for v in measured)/n))
    rear = [e for r in results for e in r.get("rear_tests", []) if e]
    slowed = {k:sum(e["initial"]-e[k]>=1 for e in rear) for k in ("observed","normal","assertive")}
    branches = [b for r in results for b in r.get("branches", []) if "ranked" in b]
    return dict(seconds=sum(r.get("seconds", 0) for r in results), distance_m=distance, inside_m=inside,
                jumps_m=sum(a["jump_m"] for a in areas), road_rank=ranks, answers=answers,
                responses=len(responses), rmse=pooled, rear_matched=len(rear), slowed=slowed,
                ranked=sum(b["ranked"] for b in branches), flips=sum(b["flips"] for b in branches))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--screen", action="store_true", help="Read map bounds and ego poses for isolation")
    source.add_argument("--index", type=Path, help="External decisions (allow/exclude) or sealed and extents boxes in ROS metres")
    parser.add_argument("--name", help="Only this recording directory")
    parser.add_argument("--game", default=city_strips.DEFAULT_GAME)
    parser.add_argument("--sd", type=Path, default=ROOT/"apps/sim/out/rosbag-sil-parity/sdmap-cache.bin")
    parser.add_argument("--inventory", action="store_true")
    parser.add_argument("--checkpoint", type=Path, help="RAW model for projected rear encounters")
    parser.add_argument("--branches", type=int, default=0, help="Compare all 16 candidates for the first N rear events per bag")
    args = parser.parse_args()
    index = json.loads(args.index.read_text(encoding="utf8")) if args.index else {}
    root = ROOT/"apps/sim/out/rosbag-sil-parity"
    run = root/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    run.mkdir(parents=True)
    areas = sealed_extents() if args.screen else None
    counts, rows = Counter(), {}
    failed = 0
    if args.branches and not args.checkpoint:
        parser.error("--branches needs --checkpoint")
    if args.checkpoint:
        import bag_branches
        driver = bag_branches.V3Driver(args.checkpoint, batch_size=16)
        decoder = bag_branches.branches.teacher.CoupledDecoder()
        pair = (bag_branches.V3Driver(driver.net), bag_branches.V3Driver(driver.net))
    for bag in sorted((ROOT/"bridge/recordings").glob("*/bag")):
        name = bag.parent.name
        if args.name and name != args.name:
            continue
        if areas:
            index = {"decisions": {name: locate(bag, areas)}}
        status = screening(index, name)
        counts[status] += 1
        if status != "eligible":
            continue
        row = rows[name] = {}
        out = run/name
        out.mkdir()
        try:
            row.update(inventory(bag))
            print(name, round(row["seconds"], 1), *row["inputs"], flush=True)
            if not args.inventory and row["inputs"][0]:
                trace, row["traffic"] = trajectory(bag)
                if len(trace) > 1:
                    row["map"] = segment(trace, args.game, args.sd.resolve(), root/"cache", bag=bag, row=row)
                    if not row["map"]["sanity"]["ok"]:
                        failed += 1
        except Exception as exc:
            row["input_error"] = str(exc)
            failed += 1
        if args.checkpoint and "local" in row:
            row["rear_tests"], row["branches"] = [], []
            for i, event in enumerate(row["traffic"]["rear_events"]):
                try:
                    result = bag_branches.rear_response(driver, event, row["area"], out, pair)
                    row["rear_tests"].append(result)
                    if i < args.branches:
                        row["branches"].append(bag_branches.compare(driver, decoder, event, row["area"], out/f"event-{i}"))
                except Exception as exc:
                    row.setdefault("event_errors", []).append([i, str(exc)])
                    failed += 1
        if not args.inventory and row.get("inputs", [False]*5)[1]:
            try:
                row["response"] = response(bag, out, row)
                failed += int("control_error" in row or row["response"] is None)
            except Exception as exc:
                row["response_error"] = str(exc)
                failed += 1
        (out/"report.json").write_text(json.dumps(row, ensure_ascii=False, allow_nan=False, indent=2), encoding="utf8")
    report = dict(counts=counts, totals=aggregate(rows), recordings=rows, errors=failed)
    (run/"summary.json").write_text(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2), encoding="utf8")
    print(run, counts, "errors", failed)
    return int(bool(failed or counts["unknown"] or not counts))


if __name__ == "__main__":
    raise SystemExit(main())
