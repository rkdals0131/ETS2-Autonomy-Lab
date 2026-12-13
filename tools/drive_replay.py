"""drive_speed driven open loop by a recording, to compare two builds' decisions.

export: the inputs drive_speed subscribes to from a recording's window (raw CDR with the log times) and
the GT ego path over it. Needs the mcap package (apps/learn/.venv-cuda):
  apps/learn/.venv-cuda/Scripts/python.exe tools/drive_replay.py export <bag_0.mcap> <window.pkl> --start 300 --seconds 120

run: a fake relay plays the window at its own pace and answers /ets2/drive/control; drive_speed runs in
autopilot mode on a lane file made from the GT ego path (no side lanes, scene or route files), engaged by the
game's cruise button (on until the session's brake pulse). The drive state carries the fake relay's arm and
no driver input; the truck does not answer the commands (the recorded motion). Writes AssistState per frame
(keyed by its stamp, the frame's GT pose stamp), the debug records and drive_speed's output. Under pixi:
  pixi run python tools/drive_replay.py run <drive_speed.exe> <window.pkl> <out.json>

compare: two runs' AssistState field by field on the frames both ticked, and their log lines without numbers.
  pixi run python tools/drive_replay.py compare <a.json> <b.json>
"""
import argparse
from contextlib import closing, contextmanager
import difflib
import json
import math
import os
from pathlib import Path
import pickle
import re
import subprocess
import sys
import tempfile
import threading
import time

TOPICS = {
    "/ets2/drive/state": ("ets2_msgs.msg", "DriveState"),
    "/ets2/vehicle/state": ("ets2_msgs.msg", "VehicleState"),
    "/ets2/vehicle/actuation": ("ets2_msgs.msg", "ActuationState"),
    "/ets2/vehicle/powertrain": ("ets2_msgs.msg", "PowertrainState"),
    "/ets2/planning/turn_signal": ("std_msgs.msg", "Int8"),
    "/ets2/planning/speed_cap": ("std_msgs.msg", "Float64"),
    "/ets2/planning/activate": ("std_msgs.msg", "UInt32"),
    "/ets2/planning/stop": ("ets2_msgs.msg", "StopPoint"),
    "/ets2/ground_truth/ego/pose": ("geometry_msgs.msg", "PoseStamped"),
    "/ets2/ground_truth/trailer/pose": ("geometry_msgs.msg", "PoseStamped"),
    "/ets2/ground_truth/traffic": ("ets2_msgs.msg", "TrafficState"),
    "/ets2/wheels/state": ("ets2_msgs.msg", "WheelState"),
    "/ets2/sensors/config": ("std_msgs.msg", "String"),
    "/ets2/game/job": ("ets2_msgs.msg", "JobInfo"),
}
LATCHED = {"/ets2/sensors/config", "/ets2/game/job"}
FIELDS = ["lcc_state", "acc_active", "lane_path_id", "lane_s_m", "lane_remaining_m", "lateral_offset_m", "heading_error_rad", "merge_offset_m",
          "lane_change_request", "lane_change_active", "turn_signal_by", "lcc_status", "wheel_angle_target_rad", "steering_target", "steering_input",
          "set_speed_mps", "target_speed_mps", "acc_mode", "accel_target_mps2", "mass_kg", "lead_valid", "lead_gap_m", "lead_speed_mps", "grade",
          "acc_mark", "acc_mark_x", "acc_mark_y", "lead_id", "target_gap_m", "curve_lateral_acceleration_mps2", "truck_front_m", "truck_rear_m"]


def export(a):
    from mcap.reader import make_reader
    with open(a.bag, "rb") as f:
        reader = make_reader(f)
        t_begin = reader.get_summary().statistics.message_start_time
        lo, hi = t_begin + int(a.start * 1e9), t_begin + int((a.start + a.seconds) * 1e9)
        latched, window = {}, []
        for _, channel, msg in reader.iter_messages(topics=list(TOPICS), ending_before=hi):
            if msg.log_time < lo:
                if channel.topic in LATCHED:
                    latched[channel.topic] = msg.data
                continue
            window.append((msg.log_time - lo, channel.topic, msg.data))
    with open(a.out, "wb") as f:
        pickle.dump({"latched": latched, "window": window}, f)
    print(len(window), "messages,", sorted(latched))


def load_window(path):
    import importlib
    from rclpy.serialization import deserialize_message
    with open(path, "rb") as f:
        data = pickle.load(f)
    types = {t: getattr(importlib.import_module(m), c) for t, (m, c) in TOPICS.items()}
    latched = {t: deserialize_message(b, types[t]) for t, b in data["latched"].items()}
    window = [(t, topic, deserialize_message(b, types[topic])) for t, topic, b in data["window"]]
    return types, latched, window


def lane_file(window, path):
    pts = []
    for _, topic, m in window:
        if topic == "/ets2/ground_truth/ego/pose":
            p = (m.pose.position.x, m.pose.position.y)
            if not pts or math.dist(pts[-1], p) >= 2.0:
                pts.append(p)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"frame_id": "world", "lane_width_m": 3.6, "path_id": 1, "revision": 1, "start_s": 0.0, "points": pts}, f)
    return len(pts)


@contextmanager
def drive_process(node, executable, params):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "apps" / "launcher"))
    from launcher import Job, StopEvent

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        with closing(Job()) as job, closing(StopEvent("DriveReplay")) as stop, tempfile.TemporaryFile(
                mode="w+", encoding="utf-8", errors="replace") as log:
            command = [executable, "--stop-event", stop.name, "--ros-args", "-p", "arm:=true"]
            for param in params:
                command.extend(["-p", param])
            proc = job.popen(command, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
            lines = []
            try:
                yield proc, lines
            finally:
                stop.set()
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            log.seek(0)
            lines.extend(log)
            if proc.returncode:
                raise RuntimeError(f"drive_speed exited with {proc.returncode}\n" + "".join(lines[-6:]))
    finally:
        executor.shutdown()
        spin.join()
        node.destroy_node()
        rclpy.shutdown()


def run(a):
    with tempfile.TemporaryDirectory(prefix="drive_replay_") as folder:
        replay(a, Path(folder) / "follow.json")


def replay(a, lane):
    os.environ["ROS_DOMAIN_ID"] = a.domain
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from ets2_msgs.msg import AssistState, DriveCommand
    from ets2_msgs.srv import DriveControl
    from std_msgs.msg import String

    types, latched, window = load_window(a.window)
    n_lane = lane_file(window, lane)
    rclpy.init()
    node = rclpy.create_node("fake_relay_replay")
    lock = threading.Lock()
    st = {"armed": False, "owner": "", "epoch": 0, "axes": 0, "sequence": 0, "cruise": 0.0, "arm_time": None}
    assist, debug, commands = [], [], []

    def control(req, res):
        with lock:
            if req.arm:
                st.update(armed=True, owner=req.owner, epoch=st["epoch"] + 1, axes=req.axes)
                if st["arm_time"] is None:
                    st["arm_time"] = time.perf_counter()
            else:
                st.update(armed=False, axes=0)
            res.success = True
            res.epoch = st["epoch"]
        return res

    def command(msg):
        with lock:
            if st["armed"] and msg.owner == st["owner"] and msg.epoch == st["epoch"]:
                st["sequence"] = msg.sequence
                if st["cruise"] > 0 and msg.brake >= 0.04:
                    st["cruise"] = 0.0
                commands.append(msg.sequence)

    def on_assist(m):
        assist.append([m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec, {f: getattr(m, f) for f in FIELDS}])

    node.create_service(DriveControl, "/ets2/drive/control", control)
    node.create_subscription(DriveCommand, "/ets2/drive/command", command, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(AssistState, "/ets2/drive/assist", on_assist, 100)
    node.create_subscription(String, "/ets2/drive/debug", lambda m: debug.append(m.data), 100)
    latch_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs = {t: node.create_publisher(types[t], t, latch_qos if t in LATCHED else 10) for t in TOPICS}
    for t, m in latched.items():
        pubs[t].publish(m)

    def publish(topic, m):
        if topic == "/ets2/drive/state":
            with lock:
                m.armed = m.active = st["armed"]
                m.owner, m.epoch, m.axes, m.sequence = st["owner"], st["epoch"], st["axes"], st["sequence"]
            m.reason = "" if m.armed else "disarmed"
            m.available = m.permitted = m.profile_supported = m.independent_axes = True
            m.throttle_manual = m.brake_manual = m.steering_manual = 0.0
        elif topic == "/ets2/vehicle/state":
            m.paused = False
        elif topic == "/ets2/vehicle/powertrain":
            with lock:
                m.cruise_control_mps = st["cruise"]
        pubs[topic].publish(m)

    params = ["engage:=autopilot", f"path_file:={lane}", *a.param]
    with drive_process(node, a.drive_speed, params) as (proc, out_lines):
        # The standby: the window's first frame again and again (cruise off 1 s, then on) until the arm.
        first = {}
        for _, topic, m in window:
            first.setdefault(topic, m)
        t0 = time.perf_counter()
        while proc.poll() is None and time.perf_counter() - t0 < 30:
            with lock:
                if st["arm_time"] is not None:
                    break
                if time.perf_counter() - t0 > 3:
                    st["cruise"] = max(1.0, first["/ets2/vehicle/state"].speed_mps)
            for topic, m in first.items():
                if topic not in LATCHED:
                    publish(topic, m)
            time.sleep(1 / 60)
        # The window at its pace from the arm.
        start = time.perf_counter()
        for t, topic, m in window:
            if proc.poll() is not None:
                break
            delay = start + t / 1e9 - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            if topic not in LATCHED:
                publish(topic, m)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump({"assist": assist, "debug": debug, "commands": len(commands), "output": out_lines, "lane_points": n_lane}, f)
    print(a.out, "lane points", n_lane, "commands", len(commands), "assist", len(assist), "debug", len(debug))
    for line in out_lines[-4:]:
        print("  ", line.rstrip())


def events(lines):
    """The log's event lines, numbers replaced, without the 1 Hz status line."""
    out = []
    for line in lines:
        if line.startswith("speed=") or line.startswith("drive.log") or "epoch=" in line:
            continue
        out.append(re.sub(r"-?\d+(\.\d+)?(e[-+]?\d+)?", "#", line.rstrip()))
    return out


def compare(a):
    A, B = (json.loads(Path(p).read_text(encoding="utf-8")) for p in (a.a, a.b))
    da, db = dict(A["assist"]), dict(B["assist"])
    common = sorted(set(da) & set(db))
    armed = [k for k in common if da[k]["acc_active"] or db[k]["acc_active"]]
    print(f"frames: a {len(da)}, b {len(db)}, both {len(common)} (armed in either {len(armed)}); commands a {A['commands']}, b {B['commands']}")
    for f in FIELDS:
        diffs = []
        for k in armed:
            x, y = da[k][f], db[k][f]
            if isinstance(x, float) and (math.isnan(x) or math.isnan(y)):
                diffs.append(0.0 if math.isnan(x) and math.isnan(y) else math.inf)
            else:
                diffs.append(abs(float(x) - float(y)))
        if not diffs:
            continue
        same = sum(d == 0 for d in diffs)
        big = sorted(diffs)
        print(f"  {f:34s} equal {same:5d}/{len(diffs)}  p99 {big[int(.99 * (len(big) - 1))]:.3g}  max {big[-1]:.3g}")
    ea, eb = events(A["output"]), events(B["output"])
    diff = [d for d in difflib.unified_diff(ea, eb, lineterm="", n=0) if not d.startswith(("---", "+++", "@@"))]
    print(f"log event lines: a {len(ea)}, b {len(eb)}, differing {len(diff)}")
    for d in diff[:20]:
        print("  ", d)


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="mode", required=True)
    e = sub.add_parser("export")
    e.add_argument("bag")
    e.add_argument("out")
    e.add_argument("--start", type=float, default=300)
    e.add_argument("--seconds", type=float, default=120)
    r = sub.add_parser("run")
    r.add_argument("drive_speed")
    r.add_argument("window")
    r.add_argument("out")
    r.add_argument("--domain", default="87")
    r.add_argument("--param", action="append", default=[], help="another drive_speed parameter, name:=value")
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    a = p.parse_args()
    {"export": export, "run": run, "compare": compare}[a.mode](a)


if __name__ == "__main__":
    main()
