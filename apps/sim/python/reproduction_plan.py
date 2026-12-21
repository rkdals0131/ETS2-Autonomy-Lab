"""Build the Dec 21 development matrix for city_batch and vec_eval, without running a policy."""
import argparse
import json
import math
from pathlib import Path
import sys

import city_strips as strips

sys.path.insert(0, str(strips.ROOT / "tools"))
from catalog.development import development

BAG = strips.ROOT / "bridge/recordings/20261221-221341-faa6a099/bag/bag_0.mcap"

# Entry ranks are left to right. Each value is the booth used for staging the
# queue, never a planner input. The two German approaches share a manual booth.
PLAZAS = {
    "germany": ("4cd14de44866b317", (1, 1)),
    "fr": ("53b3632b2d10001", (15, 16, 6)),
    "france": ("4df141890370001", (10, 1)),
}
# Existing development strips and their approach and traffic lanes.
ROAD = {
    "corner": ("corner", None, 0, 55, "r:279696e4378d0029:f:0", 25, 27),
    "roundabout": ("s42-drive4-rb", "r:2f99e81866874ef5:f:0", 37, 29, "j:2f99e818b0074f4a:9", 5, 16),
    "motorway": ("s57-hannover", "r:456b66acf76c00dd:f:2", 50, 58, "r:456b66acf76c00dd:f:2", 95, 18),
    "merge": ("s42-drive2-exit", "r:4cd14de497268b6b:f:1", 95, 52, "j:4cd14de478a68b6c:3", 6, 39),
}


def read(path):
    if not development(Path(path).resolve()):
        raise ValueError("Expected a development strip or graph")
    return json.loads(Path(path).read_text(encoding="utf8"))


def prepare(folder, game):
    """Extract the two recorded routes and two additional mapped French plazas."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    folder.mkdir(parents=True, exist_ok=False)
    routes = {1: ("corner", 87, 96, "279696e4ae4d0051"), 15: ("germany", 46, 52, PLAZAS["germany"][0])}
    with BAG.open("rb") as stream:
        messages = make_reader(stream, decoder_factories=[DecoderFactory()])
        for _, _, _, msg in messages.iter_decoded_messages(topics=["/ets2/map/route"]):
            route = json.loads(msg.data).get("content") or {}
            if route.get("revision") not in routes:
                continue
            name, first, end, uid = routes[route["revision"]]
            if not any(item["uid"] == uid for item in route["items"][first:end]):
                continue
            source = folder / (name + ".source.json")
            source.write_text(json.dumps(route), encoding="utf8")
            strips.make(argparse.Namespace(name=name, maps=folder/name, route=source, from_item=first, to_item=end,
                                           dotnet=strips.DEFAULT_DOTNET, provider=strips.DEFAULT_PROVIDER, game=game,
                                           sdmap_cache=folder/"sdmap-cache.bin", force=False))
            del routes[route["revision"]]
            if not routes:
                break
    if routes:
        raise ValueError(f"Missing recorded approaches {list(routes)}")
    provider = [str(strips.DEFAULT_DOTNET), str(strips.DEFAULT_PROVIDER), "--game", game]
    for name, start in [("fr", "-23943.65,-28307.08,-88"), ("france", "-37188.73,-26335.38,-2")]:
        root = folder/name
        root.mkdir()
        graph = root / (name + ".json")
        junctions = root / (name + ".junctions.json")
        strips.run(provider + ["--export-lane-graph", "--from", start, "--distance-m", "630", "--out", str(graph)])
        ids = strips.graph_summary(read(graph))["junction_items"]
        strips.run(provider + ["--dump-junction-near", start.rsplit(",", 1)[0]+",1",
                               "--dump-junction", ",".join(ids)], out=junctions)
        strips.run([sys.executable, str(Path(strips.__file__)), "c1route", "--graph", str(graph),
                    "--junctions", str(junctions), "--maps", str(root), "--name", name])


def scenario(strip, name, rank, case, start, speed, injection=None, *, measured=False, seconds=None):
    if seconds is None:
        seconds = 120 if name in PLAZAS else 90 if name == "corner" else 45
    seed = 61221
    pose = ["--start-base" if measured else "--start", ",".join(map(str, start))]
    args = [*pose, "--map-name", name, "--start-speed", str(speed),
            "--set-speed", "90", "--seconds", str(seconds), "--seed", str(seed), "--no-traffic",
            "--no-samples", "--max-standing-s", "40", "--overtake", "auto", "--ets2-parity",
            "--junction-paths", "--turn-conflicts"]
    for key in ("graph", "junctions", "route", "signals"):
        if strip.get(key):
            args.extend(["--"+key, strip[key]])
    if name in PLAZAS:
        args.append("--closed-tolls")
    if injection:
        args.extend(["--inject", injection])
    key = f"{name}-{rank}-{case}"
    return dict(name=key, base=key, strip=name, case=case, lane=rank, route_kind="own", turn="own",
                overtake="auto", seed=seed, base_seed=seed, args=args, phase=1, dump=False,
                policy="v3", model="apps/learn/runs/v3-stage5/v3/r0_s5/best.pt", mppi_args="--v3-hybrid")


def recorded_starts(frame_ids, begin, end, *, towing=False):
    """Join SDK state to poses at the same stamp. Never feed later poses to the policy."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    from sil_replay import stamp, yaw

    frames = {frame: {} for frame in frame_ids}
    poses = {}
    topics = ["vehicle/state", "drive/state", "vehicle/actuation", "vehicle/powertrain", "ground_truth/ego/pose"]
    if towing:
        topics.append("ground_truth/trailer/pose")
    with BAG.open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()])
        t0 = reader.get_summary().statistics.message_start_time
        for _, ch, _, msg in reader.iter_decoded_messages(
                topics=["/ets2/"+k for k in topics], starting_at=t0+begin*10**9, ending_before=t0+end*10**9):
            key = ch.topic.removeprefix("/ets2/")
            if key.endswith("/pose"):
                poses[key, stamp(msg)] = msg.pose
            elif msg.sdk_frame in frames:
                frames[msg.sdk_frame][key] = msg
    for frame, data in frames.items():
        state = data["vehicle/state"]
        drive = data["drive/state"]
        pose = poses["ground_truth/ego/pose", stamp(state)]
        if state.paused or not drive.active:
            raise ValueError(f"Missing active driving state for SDK frame {frame}")
        angle = yaw(pose.orientation)
        start = [pose.position.x, pose.position.y, math.degrees(angle), drive.steering_applied]
        if towing:
            trailer = poses["ground_truth/trailer/pose", stamp(state)]
            start.append(math.degrees(math.remainder(angle-yaw(trailer.orientation), math.tau)))
        limit = data["vehicle/powertrain"].speed_limit_mps*3.6
        options = ["--start-gear", str(data["vehicle/actuation"].engine_gear), "--start-limit-kmh", str(limit),
                   "--speed-offset-percent", "9"]
        yield frame, start, state.speed_mps*3.6, options


def apply_recorded_latency(runs):
    """Replay worker service times from the first Dec 21 stale burst, without replaying the decisions."""
    from sil_replay import messages, service_us

    # Start ten 10 Hz requests before the first expired scene (step 1059).
    first = 1049
    seconds = max(int(r["args"][r["args"].index("--seconds")+1]) for r in runs)
    service = []
    previous = None
    for _, _, msg in messages(BAG, "planning/mppi"):
        item = json.loads(msg.data)
        if item.get("kind") != "answer" or item.get("policy_log") != "mppi-20261221-221339.jsonl.gz":
            continue
        step = item["policy_step"]
        if step >= first:
            if previous is None or step != first+len(service):
                raise ValueError("Missing policy timing in the Dec 21 recording")
            service.append(service_us(item["stamp_ns"], item["answer_ns"], previous))
            if len(service) == 10*seconds+1:
                break
        previous = item["answer_ns"]
    else:
        raise ValueError("Recording does not cover the requested duration")
    timings = json.dumps(service, separators=(",", ":"))
    for row in runs:
        row["args"].extend(["--policy-service-us", timings])
        row["name"] += "-latency"


def cases(folder, *, delayed_merge=False, recorded_approach=False, recorded_corner=False):
    if recorded_corner:
        strip = read(folder/"corner"/"corner.strip.json")
        # 22:15:10.142, 8 s from the measured turn exit, 5,428.5 kg of cargo
        # plus the tractor and box trailer in acc_mass_prior.hpp.
        for frame, point, speed, options in recorded_starts([82534], 86, 89, towing=True):
            row = scenario(strip, "corner", 0, f"sdk-{frame}", point, speed, measured=True, seconds=8)
            row["args"].extend([*options, "--rig", "single-lowered", "--mass-kg", "25755.5"])
            yield row
        return
    for name, (uid, numbers) in PLAZAS.items():
        if (delayed_merge or recorded_approach) and name != "germany":
            continue
        strip = read(folder/name/(name+".strip.json"))
        graph = read(strip["graph"])
        lanes = {lane["id"]: lane for lane in graph["lanes"]}
        if not graph.get("toll_booths"):
            raise ValueError("Rebuild map_lane_provider in Release and prepare fresh toll strips")
        booths = {b["semaphore"]: b for b in graph["toll_booths"]
                  if b["prefab"] == uid and b["entry"] == 0 and b["usable"]}
        for rank, (start, number) in enumerate(zip(strip["lane_starts"], numbers, strict=True)):
            b = booths[number]
            other = min((v for k, v in booths.items() if k != number),
                        key=lambda v: math.hypot(v["x"]-b["x"], v["y"]-b["y"]))
            lane = lanes[f"j:{uid}:{b['curve']}"]
            adjacent = lanes[f"j:{uid}:{other['curve']}"]
            back = strips._cum(lane["points"])[-1]+6
            queue = (f"lane={lane['id']};back={back};near={b['x']},{b['y']},45;"
                     "initial=0;speed=32;name=queue")
            merge = f"lane={adjacent['id']};s=6;at=toll_pass;delay=0.5;initial=8;speed=27;name=merge"
            if delayed_merge or recorded_approach:
                # Dec 21 measured 6.898 s before opening. The second car
                # follows the first through the same downstream merge.
                delayed = ["--manual-toll-delay-s", "7", "--inject",
                           f"lane={adjacent['id']};s=6;at=toll_pass;delay=3.5;initial=8;speed=27;name=second"]
                if recorded_approach:
                    # Aligned and displaced starts on either side of the split.
                    frames = [142964, 143265, 143350, 143405, 143467]
                    for frame, point, speed, options in recorded_starts(frames, 1120, 1134):
                        row = scenario(strip, name, rank, f"sdk-{frame}", point, speed, merge, measured=True)
                        row["args"].extend([*delayed, "--rig", "solo-lowered", *options])
                        yield row
                    return
                row = scenario(strip, name, rank, "delayed-merge", start, 55, merge)
                row["args"].extend(delayed)
                yield row
                continue
            for case, injection in (("empty", None), ("queue", queue), ("merge", merge)):
                yield scenario(strip, name, rank, case, start, 55, injection)
    if delayed_merge:
        return
    for name, (src, lane, station, speed, other, at, pace) in ROAD.items():
        root = folder/src if name == "corner" else strips.ROOT/"apps/sim/out"/("maps-"+src[:3])
        strip = read(root/(src+".strip.json"))
        lanes = {l["id"]: l for l in read(strip["graph"])["lanes"]}
        start = strip["lane_starts"][0]
        if lane:
            points = lanes[lane]["points"]
            p, yaw = strips._at(points, strips._cum(points), station)
            start = [p[0], p[1], math.degrees(yaw)]
        injection = f"lane={lanes[other]['id']};s={at};at=0;speed={pace}"
        yield scenario(strip, name, 0, "empty", start, speed)
        yield scenario(strip, name, 0, "traffic", start, speed, injection)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--maps", type=Path, required=True)
    parser.add_argument("--prepare", action="store_true", help="extract strips into a new directory")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--delayed-merge", action="store_true", help="only German 7 s payment and two merging cars")
    group.add_argument("--recorded-approach", action="store_true", help="start from measured German booth approach poses")
    group.add_argument("--recorded-corner", action="store_true", help="8 s from the laden truck's measured turn exit")
    parser.add_argument("--recorded-latency", action="store_true", help="apply Dec 21 service times to policy runs")
    parser.add_argument("--game", default=strips.DEFAULT_GAME)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if not development(args.maps.resolve()) or not development(args.out.resolve()):
        parser.error("Use development paths only")
    if args.out.exists():
        parser.error("Choose a new plan path")
    if args.prepare:
        prepare(args.maps.resolve(), args.game)
    plan = list(cases(args.maps, delayed_merge=args.delayed_merge, recorded_approach=args.recorded_approach,
                      recorded_corner=args.recorded_corner))
    if args.recorded_latency:
        apply_recorded_latency(plan)
    with args.out.open("x", encoding="utf8") as output:
        json.dump({"runs": plan}, output, indent=1)
