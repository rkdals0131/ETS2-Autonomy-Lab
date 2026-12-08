"""drive_speed's frame timing against a fake relay.

run: the fake relay publishes /ets2/vehicle/state then /ets2/drive/state on a frame timeline (arrival
intervals of /ets2/drive/state in ms, one per line), answers /ets2/drive/control, and moves a point-mass
speed plant with the commands. It starts drive_speed (start mode, no lane), stops it through
--stop-event, and prints for every /ets2/drive/command the age of the newest state published before its
sent_steady_ns, and the intervals between commands. Under the pixi environment (rclpy, ets2_msgs):
  pixi run python tools/drive_frame_timing.py run <drive_speed.exe> <intervals.txt> [--seconds 30]

export: the timeline from a recording, the longest stretch without a 200 ms gap. Needs the mcap package
(apps/learn/.venv-cuda):
  apps/learn/.venv-cuda/Scripts/python.exe tools/drive_frame_timing.py export <bag_0.mcap> <intervals.txt>
"""
import argparse
import ctypes
import os
import subprocess
import threading
import time
import uuid

import numpy as np


def export(a):
    from mcap.reader import make_reader
    arr = []
    with open(a.bag, "rb") as f:
        for _, _, msg in make_reader(f).iter_messages(topics=["/ets2/drive/state"]):
            arr.append(msg.log_time)
    arr = np.array(sorted(arr), dtype=np.float64) / 1e6
    gaps = np.where(np.diff(arr) > 200)[0]
    bounds = np.concatenate([[0], gaps + 1, [len(arr)]])
    lo, hi = max(zip(bounds[:-1], bounds[1:]), key=lambda x: x[1] - x[0])
    d = np.diff(arr[lo:hi])
    np.savetxt(a.out, d, fmt="%.4f")
    print(len(d), "intervals, mean", round(d.mean(), 3), "ms")


def run(a):
    os.environ["ROS_DOMAIN_ID"] = a.domain
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from ets2_msgs.msg import DriveCommand, DriveState, VehicleState
    from ets2_msgs.srv import DriveControl

    rclpy.init()
    node = rclpy.create_node("fake_relay_timing")
    lock = threading.Lock()
    st = {"armed": False, "owner": "", "epoch": 0, "axes": 0, "sequence": 0, "throttle": 0.0, "brake": 0.0}
    commands = []  # (sent_ns, recv_ns, sequence)

    def control(req, res):
        with lock:
            if req.arm:
                st.update(armed=True, owner=req.owner, epoch=st["epoch"] + 1, axes=req.axes)
            else:
                st.update(armed=False, axes=0)
            res.success = True
            res.epoch = st["epoch"]
        return res

    def command(msg):
        now = time.perf_counter_ns()
        with lock:
            if st["armed"] and msg.owner == st["owner"] and msg.epoch == st["epoch"]:
                st.update(sequence=msg.sequence, throttle=msg.throttle, brake=msg.brake)
                commands.append((msg.sent_steady_ns, now, msg.sequence))

    node.create_service(DriveControl, "/ets2/drive/control", control)
    node.create_subscription(DriveCommand, "/ets2/drive/command", command, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    pub_drive = node.create_publisher(DriveState, "/ets2/drive/state", 1)
    pub_vehicle = node.create_publisher(VehicleState, "/ets2/vehicle/state", 1)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()

    event_name = "drive_frame_timing_" + uuid.uuid4().hex
    kernel32 = ctypes.windll.kernel32
    kernel32.CreateEventW.restype = ctypes.c_void_p
    event = kernel32.CreateEventW(None, True, False, event_name)
    proc = subprocess.Popen([a.drive_speed, "--stop-event", event_name, "--ros-args", "-p", "arm:=true", "-p", "target_speed_mps:=15.0",
                             "-p", "debug:=false"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    out_lines = []
    reader = threading.Thread(target=lambda: out_lines.extend(proc.stdout), daemon=True)
    reader.start()

    intervals = np.loadtxt(a.intervals)[a.skip:] / 1000.0
    published = []
    speed = 10.0
    frame = 0
    stamp_us = 0
    t_next = time.perf_counter()
    end = t_next + a.seconds
    i = 0
    while time.perf_counter() < end and proc.poll() is None:
        dt_sim = 1 / 60
        with lock:
            accel = 2.0 * st["throttle"] - 6.0 * st["brake"] - 0.1
            speed = max(0.0, speed + accel * dt_sim)
            armed, owner, epoch, axes, seq = st["armed"], st["owner"], st["epoch"], st["axes"], st["sequence"]
        frame += 1
        stamp_us += 16_666
        vs = VehicleState()
        vs.header.stamp.sec, vs.header.stamp.nanosec = stamp_us // 1_000_000, (stamp_us % 1_000_000) * 1000
        vs.sdk_frame = frame
        vs.speed_mps = speed
        vs.engine_rpm = 1200.0
        ds = DriveState()
        ds.header.stamp = vs.header.stamp
        ds.sdk_frame = frame
        ds.available = ds.permitted = ds.profile_supported = True
        ds.armed, ds.active, ds.owner, ds.epoch, ds.sequence, ds.axes = armed, armed, owner, epoch, seq, axes
        ds.reason = "" if armed else "disarmed"
        ds.independent_axes = True
        ds.steering_applied = 0.0
        ds.throttle_applied = 0.0
        ds.brake_applied = 0.0
        pub_vehicle.publish(vs)
        pub_drive.publish(ds)
        published.append(time.perf_counter_ns())
        t_next += intervals[i % len(intervals)]
        i += 1
        delay = t_next - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
    kernel32.SetEvent(ctypes.c_void_p(event))
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()

    pub = np.array(published, dtype=np.int64)
    cmd = np.array(commands, dtype=np.int64)
    print("drive_speed output (last lines):")
    for line in out_lines[-6:]:
        print("  ", line.rstrip())
    if len(cmd) < 10:
        print("too few commands:", len(cmd))
        return
    cmd = cmd[50:]  # past the arm
    sent = cmd[:, 0]
    j = np.searchsorted(pub, sent, side="right") - 1
    ok = j >= 0
    age = (sent[ok] - pub[j[ok]]) / 1e6
    iv = np.diff(sent) / 1e6
    fi = np.diff(pub) / 1e6
    print(f"{a.label} frames {len(pub)} (interval mean {fi.mean():.2f} ms), commands {len(cmd)}")
    pct = lambda x: " ".join(f"{q}:{np.percentile(x, q):.2f}" for q in (5, 50, 95))
    print(f"  state age at sent ms: mean {age.mean():.2f} {pct(age)} max {age.max():.2f}")
    print(f"  command interval ms: mean {iv.mean():.2f} {pct(iv)} max {iv.max():.2f}")
    bins = [0, 2, 5, 10, 14, 17, 19, 21, 23, 26, 30, 34, 40, 60, 1000]
    h, _ = np.histogram(iv, bins=bins)
    print("  interval histogram (% per bin from):", " ".join(f"{b}:{100 * c / len(iv):.1f}" for b, c in zip(bins[:-1], h) if c))
    h, _ = np.histogram(age, bins=[0, 1, 2, 3, 5, 10, 15, 20, 25, 30, 1000])
    print("  age histogram (% per bin from):", " ".join(f"{b}:{100 * c / len(age):.1f}" for b, c in zip([0, 1, 2, 3, 5, 10, 15, 20, 25, 30], h) if c))



def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="mode", required=True)
    e = sub.add_parser("export")
    e.add_argument("bag")
    e.add_argument("out")
    r = sub.add_parser("run")
    r.add_argument("drive_speed")
    r.add_argument("intervals")
    r.add_argument("--seconds", type=float, default=30)
    r.add_argument("--skip", type=int, default=2000, help="intervals skipped at the timeline's start")
    r.add_argument("--domain", default="79")
    r.add_argument("--label", default="")
    a = p.parse_args()
    if a.mode == "export":
        export(a)
    else:
        run(a)

if __name__ == "__main__":
    main()
