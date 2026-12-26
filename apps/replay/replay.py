"""Replay a drive recording into the real planner (ros2/install's planner.exe, started with the launcher's
command line) at its own speed, with lane files from the map provider in offline follow mode, and
record what the planner decides. No game: the provider reads the game's archives only.

    pixi run python apps/replay/replay.py bridge/recordings/20261201-010731-6e11b4e7 --switches rules --out apps/replay/out/drive1-rules

What runs (all in ROS domain 72, discovery on localhost only, below normal priority unless --priority normal):
- this process: publishes the bag's planner inputs (replay_lib.INPUT_TOPICS) as recorded (raw CDR, the
  message definitions are unchanged since the 1.62 recordings, but for TrafficState: a recording before
  ets2_msgs 0.8.0 gets the empty intent sequences appended, replay_lib.with_empty_intent) at their log
  times, and records the planner's outputs (OUTPUT_TOPICS) with the bag time they arrived at;
- the provider (--follow --snapshot -): every 0.5 s of bag time the latest recorded ego pose as a snapshot
  line, writing <out>/lane/follow-lane.json (+ .left/.right) that the planner reads as path_file; each lane
  file revision is copied to <out>/lanes/. With --recorded-map the recording itself supplies these files;
- the planner: launcher.planner_command with the chosen switches (rules = the traffic rules switch), from
  ros2/install or the colcon install folder given with --install (an own build's);
- with --neural shadow --checkpoint FILE: run the network offline in a child (the CUDA
  environment's python, --neural-python), fed the axles, wheels and vehicle configuration from the bag
  (replay_lib.NEURAL_TOPICS) and the provider's scene file (180 m, as live); its answers on
  /ets2/planning/neural go to <out>/neural.jsonl with their age on arrival, its own log to <out>/neural-*.jsonl.gz;
- with --neural-samples: save answers, candidate paths and recorded /tf to <out>/foxglove (MCAP).
- with --occupancy: the install's occupancy node on the bag's LiDAR range images and transforms
  (replay_lib.OCCUPANCY_TOPICS) and the lane file, its blocked_m and near grid in place of the recorded ones;
  its output in <out>/occupancy.log.

The route file next to the lane file (<out>/lane/follow-lane.route.json, read by the provider's --route
and the planner's destination) follows --route / --route-at; without them it says "no route".
Then report.py writes the timeline, the summary and the fidelity numbers (unless --no-report).
"""
import argparse
from contextlib import closing
import ctypes
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import uuid

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
sys.path.insert(0, str(HERE))
import replay_lib as rl  # noqa: E402

NEURAL_PYTHON = ROOT / "apps/learn/.venv-cuda/Scripts/python.exe"

DOMAIN_ID = 72
DOTNET = ROOT / "research" / "tools" / "dotnet10" / "dotnet.exe"
DEFAULT_PROVIDER = ROOT / "bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll"
DEFAULT_INSTALL = ROOT / "ros2" / "install"
DEFAULT_GAME = r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2"
PRIORITIES = {"below": 0x00004000, "normal": 0x00000020}  # BELOW_NORMAL_PRIORITY_CLASS, NORMAL_PRIORITY_CLASS
MAP_FILES = {"/ets2/map/lane_file/" + side: side for side in ("main", "left", "right")}
MAP_FILES.update({"/ets2/map/route": "route", "/ets2/map/scene": "scene"})


def write_json_replacing(path, data):
    # Match the provider's replace retry while a Windows planner reader holds the previous file.
    temporary = path.with_name(path.name + ".tmp")
    if data is not None:
        temporary.write_text(json.dumps(data), encoding="utf-8", newline="\n")
    try:
        for attempt in range(41):
            try:
                if data is None:
                    path.unlink(missing_ok=True)
                else:
                    os.replace(temporary, path)
                break
            except PermissionError:
                if attempt == 40:
                    raise
                time.sleep(.025)
    finally:
        if data is not None:
            temporary.unlink(missing_ok=True)


class BagClock:
    """Bag time (ns) from the wall clock once playback has started: bag_t0 at wall_t0, at rate."""

    def __init__(self, bag_t0, rate):
        self.bag_t0, self.rate, self.wall_t0 = bag_t0, rate, None

    def start(self):
        self.wall_t0 = time.perf_counter()

    def due(self, t_ns):
        return self.wall_t0 + (t_ns - self.bag_t0) / 1e9 / self.rate

    def now_ns(self):
        if self.wall_t0 is None:
            return None
        return self.bag_t0 + int((time.perf_counter() - self.wall_t0) * self.rate * 1e9)


class Feeder(threading.Thread):
    """Every period_s of bag time: the latest ego pose to the provider, its answer line logged, the
    lane files copied when it wrote them."""

    def __init__(self, provider, clock, lane_file, lanes_dir, status_log, period_s=0.5):
        super().__init__(daemon=True)
        self.provider, self.clock, self.lane_file, self.lanes_dir = provider, clock, lane_file, lanes_dir
        self.status_log, self.period_ns = status_log, int(period_s * 1e9)
        self.lock = threading.Lock()
        self.pose = None
        self.stopping = threading.Event()
        self.copies = 0
        self.sides = (None, None)
        self.recorded = {}
        self.index = open(lanes_dir / "index.jsonl", "w", encoding="utf-8", newline="\n")
        self.error = None

    def set_pose(self, t_ns, pose):
        with self.lock:
            self.pose = (t_ns, pose)

    def send(self, t_ns, pose, now_ns):
        """One snapshot and its answer (the provider answers every line)."""
        started = time.perf_counter()
        self.provider.stdin.write(rl.snapshot_line(*pose) + "\n")
        self.provider.stdin.flush()
        line = self.provider.stdout.readline()
        if not line:
            raise RuntimeError("the provider stopped answering (see provider.log)")
        status = json.loads(line)
        status["t_ns"] = now_ns
        status["pose_t_ns"] = t_ns
        status["truck"] = [round(pose[0], 2), round(pose[1], 2)]
        status["answer_ms"] = round((time.perf_counter() - started) * 1000, 1)
        sides = (status.get("left_path_id"), status.get("right_path_id"))
        if status.get("updated") or sides != self.sides:
            self.copy(status)
            self.sides = sides
        self.status_log.write(json.dumps(status) + "\n")
        return status

    def copy(self, status):
        self.copies += 1
        entry = {"t_ns": status["t_ns"], "revision": status.get("revision"), "path_id": status.get("path_id"),
                 "left_path_id": status.get("left_path_id"), "right_path_id": status.get("right_path_id")}
        for side, name in (("main", self.lane_file), ("left", rl_side(self.lane_file, "left")), ("right", rl_side(self.lane_file, "right"))):
            target = self.lanes_dir / f"{self.copies:04d}-{side}.json"
            try:
                shutil.copyfile(name, target)
                entry[side] = target.name
            except OSError:
                entry[side] = None
        self.index.write(json.dumps(entry) + "\n")
        self.index.flush()

    def restore(self, topic, data, t_ns):
        """The provider document in record/map_files.hpp, including explicit side-lane removal."""
        from rclpy.serialization import deserialize_message
        from std_msgs.msg import String
        side = MAP_FILES[topic]
        content = json.loads(deserialize_message(data, String).data)["content"]
        path = self.lane_file if side == "main" else rl_side(self.lane_file, side)
        write_json_replacing(path, content)
        if side in ("main", "left", "right"):
            self.recorded[side] = content or {}
            main = self.recorded.get("main", {})
            self.copy(dict(t_ns=t_ns, revision=main.get("revision"), path_id=main.get("path_id"),
                           left_path_id=self.recorded.get("left", {}).get("path_id"),
                           right_path_id=self.recorded.get("right", {}).get("path_id")))

    def run(self):
        try:
            next_ns = None
            while not self.stopping.is_set():
                now = self.clock.now_ns()
                with self.lock:
                    pose = self.pose
                if now is None or pose is None:
                    time.sleep(0.01)
                    continue
                if next_ns is None:
                    next_ns = now
                if now < next_ns:
                    time.sleep(min(0.05, (next_ns - now) / 1e9 / self.clock.rate))
                    continue
                self.send(pose[0], pose[1], now)
                next_ns += self.period_ns
                after = self.clock.now_ns()
                if after > next_ns:   # a slow answer (the map reopening): no catching up, as the live loop
                    next_ns = after
        except Exception as error:  # noqa: BLE001 - reported at the end
            self.error = error
        finally:
            self.index.close()


def rl_side(path, side):
    """The planner's side_file: follow-lane.json -> follow-lane.left.json."""
    return path.with_name(path.stem + "." + side + path.suffix)


def bag_reader(bag, topics):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    return reader


def bag_metadata(bag):
    import rosbag2_py
    info = rosbag2_py.Info().read_metadata(str(bag), "mcap")
    start = info.starting_time
    start_ns = int(start.nanoseconds) if hasattr(start, "nanoseconds") else int(start.timestamp() * 1e9)
    duration = info.duration
    duration_ns = int(duration.nanoseconds) if hasattr(duration, "nanoseconds") else int(duration.total_seconds() * 1e9)
    return start_ns, duration_ns


def bag_topics(bag):
    import rosbag2_py
    info = rosbag2_py.Info().read_metadata(str(bag), "mcap")
    return {t.topic_metadata.name for t in info.topics_with_message_count}


def first_pose(bag, from_ns):
    reader = bag_reader(bag, [rl.POSE])
    while reader.has_next():
        _, data, t = reader.read_next()
        if t >= from_ns:
            return t, rl.pose_from_cdr(data)
    raise RuntimeError("no ego pose in the bag")


# The variables the pixi activation (ros2/activate.bat) points at ros2/install, and the folder of the
# install each entry names.
INSTALL_VARIABLES = {"AMENT_PREFIX_PATH": "", "CMAKE_PREFIX_PATH": "", "COLCON_PREFIX_PATH": "", "PATH": "bin",
                     "PYTHONPATH": "Lib/site-packages"}


def install_environment(env, install):
    """The environment for a planner from another colcon install folder (--install). The default ros2/install
    is already there (ros2/activate.bat): env unchanged. An install with its own ets2_msgs (an own build of
    ets2_msgs and ets2_autonomy) takes the default's place in every variable of INSTALL_VARIABLES, so neither
    the planner nor this process loads the launcher's message DLLs (P1-13: this process held
    ros2/install/bin/ets2_msgs__rosidl_generator_c.dll open, and the launcher's build could not replace it).
    Without its own ets2_msgs it goes first on AMENT_PREFIX_PATH (ros2 run finds the package's planner.exe
    and its share/config/behavior.xml there) and its bin first on PATH, as before."""
    install = Path(install).resolve()
    default = DEFAULT_INSTALL.resolve()
    if install == default:
        return dict(env)
    out = dict(env)
    if not (install / "share" / "ets2_msgs").is_dir():
        out["AMENT_PREFIX_PATH"] = os.pathsep.join([str(install)] + [p for p in env.get("AMENT_PREFIX_PATH", "").split(os.pathsep) if p])
        out["PATH"] = os.pathsep.join([str(install / "bin"), env.get("PATH", "")])
        return out
    for name, sub in INSTALL_VARIABLES.items():
        mine = str(install / sub) if sub else str(install)
        kept = [p for p in env.get(name, "").split(os.pathsep) if p and not under(p, default)]
        out[name] = os.pathsep.join([mine] + kept)
    return out


def under(path, folder):
    """Whether path is folder or inside it."""
    try:
        Path(path).resolve().relative_to(folder)
        return True
    except (ValueError, OSError):
        return False


def use_install(install):
    """This process's own ROS (the bag reader, rclpy, the message classes) from install too (install_environment):
    called before any of them is imported."""
    env = install_environment(os.environ, install)
    os.environ.clear()
    os.environ.update(env)
    site = str(Path(install).resolve() / "Lib" / "site-packages")
    if site in env.get("PYTHONPATH", "").split(os.pathsep):
        sys.path[:] = [site] + [p for p in sys.path if not under(p, DEFAULT_INSTALL.resolve())]


def planner_command(path_file, spec, event_name, extra, neural="off", neural_log_dir=None, offset=None,
                    checkpoint=None, neural_python=NEURAL_PYTHON):
    """The launcher's planner command line (apps/launcher/launcher.py planner_command): "rules" is its
    traffic rules switch exactly; another combination is the switch-off command plus those switches. offset:
    the autopilot's (unit, value) for the network's speed rule (None: the launcher's default)."""
    import launcher
    names = rl.switch_names(spec)
    choices = {"offset_unit": offset[0], "offset_value": offset[1]} if offset else {}
    if names == list(rl.RULE_SWITCHES):
        command = launcher.planner_command(path_file, choices | {"stops": True}, event_name)
    else:
        command = launcher.planner_command(path_file, choices | {"stops": False}, event_name)
        for name in names:
            command += ["-p", f"{name}:=true"]
    if neural == "shadow":
        if not checkpoint:
            raise ValueError("shadow replay requires a checkpoint")
        value = subprocess.list2cmdline(["--v3", str(checkpoint)]).replace("'", "''")
        command += ["-p", "neural:=shadow", "-p", "neural_python:=" + str(neural_python),
                    "-p", "neural_script:=" + str(ROOT / "apps/sim/python/traj_policy.py"),
                    "-p", "neural_log_dir:=" + str(neural_log_dir), "-p", "engage:=autopilot",
                    "-p", f"neural_args:='{value}'"]
        for name, value in launcher.offset_parameters(choices):
            command += ["-p", f"{name}:={value}"]
    for item in extra:
        command += ["-p", item]
    return command


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("recording", help="the recording folder (bridge/recordings/<name>, with bag/)")
    parser.add_argument("--out", required=True, help="output folder (created; must be empty or new)")
    parser.add_argument("--switches", default="rules", help="rules (the launcher's traffic rules switch), off, or a comma list of " + ", ".join(rl.RULE_SWITCHES))
    parser.add_argument("--param", action="append", default=[], help="another planner parameter, name:=value (repeatable)")
    parser.add_argument("--route", help="route file for the whole replay (copied next to the lane file)")
    parser.add_argument("--recorded-map", action="store_true", help="restore lane files, route and scene from the bag instead of running the provider")
    parser.add_argument("--route-at", action="append", default=[], help="TIME=FILE or TIME=none: the route from then on (TIME +seconds from the bag's start or HH:MM:SS[.f] local)")
    parser.add_argument("--from", dest="start", help="start time (as --route-at's TIME); default the bag's start")
    parser.add_argument("--to", dest="end", help="end time; default the bag's end")
    parser.add_argument("--seed", default="auto", help="where the provider's first lane starts: x,y (ROS world; the heading the bag's first pose's), "
                        "auto (the live provider's first placement from the launcher log's follow.log, when within 500 m), or none (the bag's first pose)")
    parser.add_argument("--rate", type=float, default=1.0, help="playback speed (1: real time; the planner's staleness rules use the wall clock)")
    parser.add_argument("--provider", default=str(DEFAULT_PROVIDER), help="map_lane_provider.dll (default: the launcher build, see bridge/map_lane_provider)")
    parser.add_argument("--game", default=os.environ.get("ETS2_DIR", DEFAULT_GAME), help="the game folder (archives read only)")
    parser.add_argument("--priority", choices=sorted(PRIORITIES), default="below", help="process priority of this replay and what it starts")
    parser.add_argument("--install", default=str(DEFAULT_INSTALL),
                        help="the colcon install folder whose planner runs (default ros2/install, the launcher's; e.g. ros2/install-p18 of an own build)")
    parser.add_argument("--no-report", action="store_true", help="skip report.py at the end")
    parser.add_argument("--neural", choices=("off", "shadow"), default="off", help="the planner's neural policy child beside it (shadow: answers recorded)")
    parser.add_argument("--neural-samples", action="store_true", help="save the neural policy's Foxglove topics alongside recorded /tf in an MCAP bag")
    parser.add_argument("--perception", action="store_true",
                        help="also the recorded LiDAR occupancy: /ets2/perception/blocked_m (the obstacle stop) and, with --neural, "
                             "the recorded /ets2/perception/occupancy_near, or without it /ets2/perception/occupancy sent under that "
                             "name (replay_lib.perception_neural_inputs)")
    parser.add_argument("--occupancy", action="store_true",
                        help="instead of the recorded perception topics: the install's occupancy node on the bag's LiDAR range images and "
                             "transforms (replay_lib.OCCUPANCY_TOPICS), its blocked_m and near grid to the planner")
    parser.add_argument("--domain-id", type=int, default=DOMAIN_ID, help=f"the ROS domain of the replay and what it starts (default {DOMAIN_ID})")
    parser.add_argument("--speed-offset", help="the autopilot's offset for the network's speed rule, e.g. 9%% or 10km/h (default: the recording's "
                        "drive.log \"Driving armed\" line in force at --from, else the launcher's default)")
    parser.add_argument("--checkpoint", type=Path, help="model file for --neural shadow")
    parser.add_argument("--neural-python", type=Path, default=NEURAL_PYTHON, help="Python for traj_policy.py")
    args = parser.parse_args(argv)
    if args.neural_samples and args.neural == "off":
        parser.error("--neural-samples requires --neural shadow")
    if args.neural == "shadow":
        if not args.checkpoint or not args.checkpoint.is_file():
            parser.error("--neural shadow requires --checkpoint FILE")
        if not args.neural_python.is_file():
            parser.error(f"no Python at {args.neural_python} (--neural-python)")
        args.checkpoint = args.checkpoint.resolve()
    elif args.checkpoint:
        parser.error("--checkpoint requires --neural shadow")
    if args.occupancy and args.perception:
        parser.error("--occupancy replaces --perception's recorded topics: give one of them")
    if args.speed_offset:
        try:
            rl.parse_offset(args.speed_offset)
        except ValueError as e:
            parser.error(str(e))

    recording = Path(args.recording).resolve()
    if args.recorded_map and (args.route or args.route_at or args.seed != "auto"):
        parser.error("--recorded-map supplies the route and lane history, incompatible with --route, --route-at or --seed")
    if args.recorded_map and "/ets2/map/lane_file/main" not in bag_topics(recording / "bag"):
        parser.error("the bag has no recorded lane files")

    import launcher
    with closing(launcher.Job()) as job, closing(launcher.StopEvent("Replay")) as stop:
        replay(args, recording, job, stop)


def replay(args, recording, job, stop):
    bag = recording / "bag"
    out = Path(args.out).resolve()
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty")
    provider_dll = Path(args.provider).resolve()
    if not args.recorded_map and not provider_dll.is_file():
        sys.exit(f"no provider at {provider_dll} (build it: see apps/replay/README.md)")
    install = Path(args.install).resolve()
    planner_exe = install / "lib" / "ets2_autonomy" / "planner.exe"
    if not planner_exe.is_file():
        sys.exit(f"no planner at {planner_exe} (--install: a colcon install folder with ets2_autonomy)")
    use_install(install)
    lane_dir, lanes_dir = out / "lane", out / "lanes"
    lane_dir.mkdir(parents=True)
    lanes_dir.mkdir()
    lane_file = lane_dir / "follow-lane.json"
    route_file = rl_side(lane_file, "route")

    # Isolation: everything this replay starts talks in its own domain (bridge/config/fastdds.xml: this machine only).
    os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
    kernel = ctypes.WinDLL("kernel32")
    priority = PRIORITIES[args.priority]
    kernel.SetPriorityClass(ctypes.c_void_p(kernel.GetCurrentProcess()), priority)

    bag_start_ns, duration_ns = bag_metadata(bag)
    play_from = rl.parse_time(args.start, bag_start_ns) if args.start else bag_start_ns
    play_to = rl.parse_time(args.end, bag_start_ns) if args.end else bag_start_ns + duration_ns
    schedule = [(play_from, args.route)] if args.route else []
    schedule += rl.parse_route_at(args.route_at, bag_start_ns)
    schedule.sort(key=lambda e: e[0])
    route_revision = [0]

    def set_route(path):
        route_revision[0] += 1
        if path is None:
            write_json_replacing(route_file, rl.unavailable_route(revision=route_revision[0]))
        else:
            write_json_replacing(route_file, json.loads(Path(path).read_text(encoding="utf-8")))
    initial = [p for t, p in schedule if t <= play_from]
    if not args.recorded_map:
        set_route(initial[-1] if initial else None)
    pending_routes = [(t, p) for t, p in schedule if t > play_from]

    run = {"recording": str(recording), "bag": str(bag), "bag_start_ns": bag_start_ns, "bag_duration_ns": duration_ns,
           "play_from_ns": play_from, "play_to_ns": play_to, "rate": args.rate, "switches": rl.switch_names(args.switches),
           "switches_spec": args.switches, "params": args.param, "domain_id": args.domain_id, "priority": args.priority,
           "install": str(install), "planner_exe": str(planner_exe), "neural": args.neural, "perception": args.perception, "occupancy": args.occupancy,
           "route_schedule": [{"t_ns": t, "clock": rl.clock_text(t), "file": p} for t, p in schedule],
           "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    logs_root = recording.parent / "logs"
    if logs_root.is_dir():
        name = rl.find_logs_folder([p.name for p in logs_root.iterdir() if p.is_dir()], recording.name)
        run["logs"] = str(logs_root / name) if name else None
    offset, offset_by = None, "launcher default"
    if args.speed_offset:
        offset, offset_by = rl.parse_offset(args.speed_offset), "--speed-offset"
    elif run.get("logs"):
        try:
            offset = rl.offset_from_drive_log((Path(run["logs"]) / "drive.log").read_text(encoding="utf-8", errors="replace"),
                                              rl.clock_text(play_from))
        except OSError:
            offset = None
        offset_by = "drive.log" if offset else offset_by
    run["speed_offset"] = {"unit": offset[0] if offset else None, "value": offset[1] if offset else None, "by": offset_by}

    env = dict(os.environ)
    provider_command = [str(DOTNET), str(provider_dll), "--game", args.game, "--follow", "--snapshot", "-",
                        "--route", str(route_file), "--out", str(lane_file),
                        "--scene-radius-m", "180" if args.neural != "off" else "0"]
    run["recorded_map"] = args.recorded_map
    run["provider_command"] = None if args.recorded_map else provider_command
    provider_log = open(out / "provider.log", "w", encoding="utf-8", newline="\n")
    env_dotnet = dict(env, DOTNET_CLI_TELEMETRY_OPTOUT="1")
    provider = None if args.recorded_map else job.popen(provider_command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=provider_log,
                                text=True, encoding="utf-8", bufsize=1, env=env_dotnet, creationflags=priority)
    status_log = open(out / "provider_status.jsonl", "w", encoding="utf-8", newline="\n")
    clock = BagClock(play_from, args.rate)
    feeder = Feeder(provider, clock, lane_file, lanes_dir, status_log)
    if args.recorded_map:
        previous = {}
        history = bag_reader(bag, MAP_FILES)
        while history.has_next():
            topic, data, t = history.read_next()
            if t >= play_from:
                break
            previous[topic] = data
        for topic, data in previous.items():
            feeder.restore(topic, data, play_from)
        del history
    else:
        # The first lane before the planner starts. The live provider ran seconds before the recording and
        # started its path where the truck was then: the lane file's arc lengths, and so when the path is
        # extended (ahead under 600 m) and what lies beyond its first 1000 m, depend on that place.
        t0_pose, pose0 = first_pose(bag, play_from)
        seed = None
        if args.seed == "auto" and run.get("logs"):
            try:
                seed = rl.seed_from_follow_log((Path(run["logs"]) / "follow.log").read_text(encoding="utf-8", errors="replace"))
            except OSError:
                seed = None
            if seed and (math.hypot(seed[0] - pose0[0], seed[1] - pose0[1]) > 500 or play_from != bag_start_ns):
                seed = None
        elif args.seed not in ("auto", "none"):
            seed = rl.parse_seed(args.seed)
        if seed:
            run["seed"] = {"x": seed[0], "y": seed[1], "back_m": round(math.hypot(seed[0] - pose0[0], seed[1] - pose0[1]), 1)}
            status = feeder.send(t0_pose, (seed[0], seed[1], pose0[2], pose0[3]), play_from)
            print(f"provider: seed lane at ({seed[0]:.0f}, {seed[1]:.0f}), {run['seed']['back_m']} m from the first pose: "
                  f"revision {status.get('revision')} error {status.get('error')} in {status['answer_ms']} ms", flush=True)
        print(f"provider: first pose at {rl.clock_text(t0_pose)} ...", flush=True)
        first = feeder.send(t0_pose, pose0, play_from)
        print(f"provider: revision {first.get('revision')} path {first.get('path_id')} error {first.get('error')} in {first['answer_ms']} ms", flush=True)

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosidl_runtime_py.utilities import get_message

    rclpy.init(domain_id=args.domain_id)
    node = rclpy.create_node("ets2_replay")
    qos = QoSProfile(depth=10)
    inputs = dict(rl.INPUT_TOPICS, **(rl.NEURAL_TOPICS if args.neural != "off" else {}))
    if args.perception:
        inputs.update(rl.PERCEPTION_TOPICS, **(rl.perception_neural_inputs(bag_topics(bag)) if args.neural != "off" else {}))
        run["near_grid"] = next((t for t in inputs if rl.PERCEPTION_AS.get(t, t) == rl.NEAR_GRID), None)
    latched_topics = ["/ets2/vehicle/configuration"]
    if args.neural != "off":
        latched_topics += list(rl.NEURAL_LATCHED)
    if args.occupancy:
        inputs.update(rl.OCCUPANCY_TOPICS, **rl.OCCUPANCY_LATCHED)
        latched_topics += list(rl.OCCUPANCY_LATCHED)
        run["near_grid"] = "occupancy node"
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = {topic: node.create_publisher(get_message(kind), rl.PERCEPTION_AS.get(topic, topic), latched if topic in latched_topics else qos)
                  for topic, kind in inputs.items()}
    # A recording from before ets2_msgs 0.8.0 against an install with it: its TrafficState gets the empty
    # intent sequences (replay_lib.with_empty_intent), decided on the first traffic message.
    from rclpy.serialization import deserialize_message
    traffic_type = get_message(rl.INPUT_TOPICS[rl.TRAFFIC])
    traffic_upgrade = None
    outputs = open(out / "outputs.jsonl", "w", encoding="utf-8", newline="\n")
    output_lock = threading.Lock()
    tree = {}
    counts = {topic: 0 for topic in rl.OUTPUT_TOPICS}
    outputs_wanted = list(rl.OUTPUT_TOPICS) + ([rl.NEURAL_OUTPUT] if args.neural != "off" else [])
    neural_log = open(out / "neural.jsonl", "w", encoding="utf-8", newline="\n") if args.neural != "off" else None

    preview = None
    if args.neural_samples:
        import rosbag2_py as bag2
        from rclpy.serialization import serialize_message
        from rclpy.qos import ReliabilityPolicy

        samples_topic = "/ets2/planning/neural_samples"
        preview = bag2.SequentialWriter()
        preview.open(bag2.StorageOptions(uri=str(out / "foxglove"), storage_id="mcap"), bag2.ConverterOptions("cdr", "cdr"))
        for i, topic in enumerate((rl.NEURAL_OUTPUT, samples_topic, "/tf"), 1):
            kind = rl.OCCUPANCY_TOPICS["/tf"] if topic == "/tf" else "std_msgs/msg/String"
            preview.create_topic(bag2.TopicMetadata(id=i, name=topic, type=kind, serialization_format="cdr"))
        counts[samples_topic] = 0
        outputs_wanted.append(samples_topic)

        def on_samples(m):
            now = clock.now_ns()
            if now is not None:
                with output_lock:
                    preview.write(samples_topic, serialize_message(m), now)
                    counts[samples_topic] += 1

    def on_neural(m):
        # Its age on arrival on the planner's steady clock (QueryPerformanceCounter, as perf_counter_ns), what
        # drive_speed would see; the trajectory left out.
        arrived = time.perf_counter_ns()
        fields = {k: v for k, v in json.loads(m.data).items() if k != "traj"}
        if "stamp_ns" in fields:
            fields["arrive_age_ms"] = round((arrived - fields["stamp_ns"]) / 1e6, 1)
        now = clock.now_ns()
        fields["t_ns"] = now
        with output_lock:
            counts[rl.NEURAL_OUTPUT] = counts.get(rl.NEURAL_OUTPUT, 0) + 1
            if preview is not None and now is not None:
                preview.write(rl.NEURAL_OUTPUT, serialize_message(m), now)
            neural_log.write(json.dumps(fields) + "\n")

    def record(topic, fields):
        now = clock.now_ns()
        if now is None:
            return
        fields = dict(fields, topic=topic, t_ns=now)
        with output_lock:
            counts[topic] += 1
            outputs.write(json.dumps(fields) + "\n")

    def on_stop(m):
        record("/ets2/planning/stop", {"path_id": m.path_id, "s": None if m.s != m.s else m.s, "reason": m.reason,
                                       "prefab_uid": m.prefab_uid, "number": m.number,
                                       "other_path_id": list(m.other_path_id), "other_s": list(m.other_s)})

    def on_behavior(m):
        if not tree:
            tree.update(node_name=list(m.node_name), node_kind=list(m.node_kind), node_parent=list(m.node_parent), fsm_state=list(m.fsm_state))
        record("/ets2/planning/behavior", {"decision": m.decision, "fsm_active": m.fsm_active, "fsm_note": m.fsm_note, "shadow": m.shadow,
                                           "node_status": "".join(str(int(s)) for s in m.node_status)})

    subscriptions = [  # noqa: F841 - held for the replay's life
        node.create_subscription(get_message(rl.OUTPUT_TOPICS["/ets2/planning/stop"]), "/ets2/planning/stop", on_stop, qos),
        node.create_subscription(get_message(rl.OUTPUT_TOPICS["/ets2/planning/behavior"]), "/ets2/planning/behavior", on_behavior, qos),
        node.create_subscription(get_message(rl.OUTPUT_TOPICS["/ets2/planning/turn_signal"]), "/ets2/planning/turn_signal",
                                 lambda m: record("/ets2/planning/turn_signal", {"data": int(m.data)}), qos),
        node.create_subscription(get_message(rl.OUTPUT_TOPICS["/ets2/planning/activate"]), "/ets2/planning/activate",
                                 lambda m: record("/ets2/planning/activate", {"data": int(m.data)}), qos),
    ]
    if neural_log:
        subscriptions.append(node.create_subscription(get_message("std_msgs/msg/String"), rl.NEURAL_OUTPUT, on_neural, qos))
    if preview is not None:
        sample_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        subscriptions.append(node.create_subscription(get_message("std_msgs/msg/String"), samples_topic, on_samples, sample_qos))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    command = planner_command(lane_file, args.switches, stop.name, args.param, args.neural, out, offset,
                              args.checkpoint, args.neural_python.resolve())
    run["planner_command"] = command
    planner_env = install_environment(env, install)
    if neural_log:
        # Only this replay's neural policy process signals the end of CUDA warm-up. A short
        # replay can otherwise end before the first request gets through.
        import _winapi
        warm_name = "Local\\ETS2AutonomyLab.Warm." + uuid.uuid4().hex
        warm_event = _winapi.CreateEventW(0, True, False, warm_name)
        planner_env["ETS2_REPLAY_WARM_EVENT"] = warm_name
    planner = job.popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                               errors="replace", env=planner_env, creationflags=priority)
    planner_log = open(out / "planner.log", "w", encoding="utf-8", newline="\n")

    def log_planner():
        for line in planner.stdout:
            now = clock.now_ns()
            stamp = rl.clock_text(now) if now is not None else "--:--:--.-"
            planner_log.write(f"{stamp} {line.rstrip()}\n")
            planner_log.flush()
    logger = threading.Thread(target=log_planner, daemon=True)
    logger.start()
    occupancy = None
    if args.occupancy:
        occupancy_command = ["ros2", "run", "ets2_autonomy", "occupancy", "--stop-event", stop.name, "--ros-args",
                             "-p", f"path_file:={lane_file}", "-p", "lidar_input:=range/compressed"]
        if args.neural == "shadow":
            occupancy_command += ["-p", "use_shadow_trajectory:=true"]
        run["occupancy_command"] = occupancy_command
        occupancy_log = open(out / "occupancy.log", "w", encoding="utf-8", newline="\n")
        occupancy = job.popen(occupancy_command, stdout=occupancy_log, stderr=subprocess.STDOUT,
                                     env=install_environment(env, install), creationflags=priority)

    # Discovery: the planner subscribed to every input and publishes every output.
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        if all(p.get_subscription_count() > 0 for p in publishers.values()) and all(node.count_publishers(t) > 0 for t in outputs_wanted):
            break
        if planner.poll() is not None:
            break
        time.sleep(0.1)
    else:
        stop.set()
        sys.exit("the planner did not connect within 60 s (see planner.log)")
    if planner.poll() is not None:
        sys.exit("the planner ended before the replay (see planner.log)")
    if occupancy is not None and occupancy.poll() is not None:
        sys.exit("the occupancy node ended before the replay (see occupancy.log)")
    time.sleep(1.0)   # its first lane read (once a second)

    if latched_topics:
        # The latched messages as they were at the start.
        first = {}
        configs = bag_reader(bag, latched_topics)
        while configs.has_next():
            topic, data, t = configs.read_next()
            if t <= play_from or topic not in first:
                first[topic] = data
        for topic, data in first.items():
            publishers[topic].publish(data)
        run["latched"] = sorted(first)
    reader = bag_reader(bag, set(inputs) | ({"/tf"} if args.neural_samples else set()) | (set(MAP_FILES) if args.recorded_map else set()))
    reader.seek(play_from)
    late = []
    late_log = open(out / "late.jsonl", "w", encoding="utf-8", newline="\n")
    published = 0
    print(f"replay {rl.clock_text(play_from)} - {rl.clock_text(play_to)} ({(play_to - play_from) / 1e9:.0f} s) at x{args.rate}, "
          f"switches {args.switches}", flush=True)
    try:
        if neural_log:
            start = time.monotonic()
            while _winapi.WaitForSingleObject(warm_event, 250) == _winapi.WAIT_TIMEOUT:
                if planner.poll() is not None or (occupancy and occupancy.poll() is not None):
                    raise RuntimeError("a replay node exited during the network's warm-up (see planner.log and occupancy.log)")
                if time.monotonic() - start > 600:
                    raise RuntimeError("the network's warm-up did not finish within 600 s (see neural-*.log)")
            run["warm_wait_s"] = round(time.monotonic() - start, 3)
        clock.start()
        if provider:
            feeder.start()
        while reader.has_next():
            topic, data, t = reader.read_next()
            if t < play_from:
                continue
            if t > play_to:
                break
            while pending_routes and pending_routes[0][0] <= t:
                set_route(pending_routes.pop(0)[1])
            wait = clock.due(t) - time.perf_counter()
            if wait > 0:
                time.sleep(wait)
            else:
                late.append(-wait)
            if topic in MAP_FILES:
                feeder.restore(topic, data, t)
                continue
            if topic == "/tf" and preview is not None:
                with output_lock:
                    preview.write(topic, data, t)
                if topic not in publishers:
                    continue
            if topic == rl.TRAFFIC:
                if traffic_upgrade is None:
                    traffic_upgrade = rl.traffic_needs_intent(data, lambda d: deserialize_message(d, traffic_type))
                    run["traffic_intent_appended"] = traffic_upgrade
                    if traffic_upgrade:
                        print("traffic: a recording before ets2_msgs 0.8.0, its TrafficState sent with empty intent arrays", flush=True)
                if traffic_upgrade:
                    data = rl.with_empty_intent(data)
            before = time.perf_counter()
            publishers[topic].publish(data)
            took = time.perf_counter() - before
            published += 1
            # Messages that went out late (the planner saw older inputs then) and slow publish calls.
            if wait < -0.02 or took > 0.02:
                late_log.write(json.dumps({"t_ns": t, "topic": topic, "late_ms": round(max(0.0, -wait) * 1000, 1),
                                           "publish_ms": round(took * 1000, 1)}) + "\n")
            if provider and topic == rl.POSE:
                feeder.set_pose(t, rl.pose_from_cdr(data))
            if feeder.error:
                raise feeder.error
            if planner.poll() is not None:
                raise RuntimeError("the planner ended during the replay (see planner.log)")
            if occupancy is not None and occupancy.poll() is not None:
                raise RuntimeError("the occupancy node ended during the replay (see occupancy.log)")
        time.sleep(1.5 / args.rate)
    finally:
        feeder.stopping.set()
        stop.set()
        for child in (planner, occupancy):
            if child is None:
                continue
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        if occupancy is not None:
            occupancy_log.close()
        if provider:
            if feeder.ident is not None:
                feeder.join(timeout=10)
            provider.stdin.close()
            try:
                provider.wait(timeout=15)
            except subprocess.TimeoutExpired:
                provider.kill()
                provider.wait()
            provider.stdout.close()
        else:
            feeder.index.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        if preview is not None:
            preview.close()
        outputs.close()
        if neural_log:
            neural_log.close()
            _winapi.CloseHandle(warm_event)
        late_log.close()
        status_log.close()
        provider_log.close()
        logger.join(timeout=5)
        planner.stdout.close()
        planner_log.close()

    late.sort()
    run.update(finished=time.strftime("%Y-%m-%d %H:%M:%S"), published=published, outputs=counts, tree=tree,
               lane_copies=feeder.copies, planner_exit=planner.returncode, provider_exit=provider.returncode if provider else None,
               occupancy_exit=None if occupancy is None else occupancy.returncode,
               publish_late_ms={"over_20ms": sum(1 for x in late if x > 0.02), "over_50ms": sum(1 for x in late if x > 0.05),
                                "p99": round(late[int(0.99 * (len(late) - 1))] * 1000, 1) if late else 0.0,
                                "max": round(late[-1] * 1000, 1) if late else 0.0})
    (out / "run.json").write_text(json.dumps(run, indent=1), encoding="utf-8", newline="\n")
    if feeder.error:
        raise feeder.error
    for child, name in ((planner, "planner"), (occupancy, "occupancy"), (provider, "provider")):
        if child and child.returncode:
            sys.exit(f"{name} exited with {child.returncode} (see {name}.log)")
    print(f"done: {published} messages, outputs {counts}, lane copies {feeder.copies}, late p99 {run['publish_late_ms']['p99']} ms", flush=True)
    if not args.no_report:
        import report
        report.main([str(out)])


if __name__ == "__main__":
    main()
