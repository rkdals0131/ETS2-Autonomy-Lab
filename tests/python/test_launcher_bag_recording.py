"""The launcher's drive recording without ROS: the recorder's command line (MCAP with zstd chunks,
the profile's cache), the recorded topics (no display-only ones) and the command start() runs.

Run: py -3 -m unittest discover -s tests/python -v
"""
from collections import deque
from pathlib import Path
import json
import sys
import tempfile
import threading
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import bag_recording  # noqa: E402
import launcher  # noqa: E402


class RecordCommandTest(unittest.TestCase):
    def test_mcap_with_zstd_chunks(self):
        command = bag_recording.record_command(Path("out") / "bag", "state", ["/a", "/b"])
        config = ROOT / "apps" / "launcher" / "mcap_storage.yaml"
        self.assertEqual(command, ["ros2", "bag", "record", "-s", "mcap", "--storage-config-file", str(config.resolve()),
                                   "-o", str(Path("out") / "bag"), "--disable-keyboard-controls",
                                   "--node-name", "ets2_drive_recorder", "--max-cache-size", str(8 * 1024**2),
                                   "--topics", "/a", "/b"])
        # MCAP chunk compression, not rosbag2's file or message compression (Foxglove and the
        # mcap reader read the chunks as they are).
        self.assertNotIn("--compression-mode", command)
        options = dict(line.split(": ", 1) for line in config.read_text(encoding="utf-8").splitlines()
                       if line and not line.startswith("#"))
        self.assertEqual(options, {"compression": '"Zstd"', "compressionLevel": '"Slow"'})
        sensors = bag_recording.record_command("bag", "sensors", ["/a"])
        self.assertEqual(sensors[sensors.index("--storage-config-file") + 1], str(config.resolve()))
        self.assertEqual(sensors[sensors.index("--max-cache-size") + 1], str(32 * 1024**2))

    def test_no_display_only_topics(self):
        topics = bag_recording.STATE_TOPICS
        self.assertEqual(len(topics), len(set(topics)))
        for display in ("/ets2/hud/markers", "/ets2/hud/road", "/ets2/overlay/path", "/ets2/overlay/style"):
            self.assertNotIn(display, topics)
        # What the HUD draws from, and what the learning tools read, stays.
        # The game's gameplay events (fines, tolls) are what the evaluation and rewards count.
        for kept in ("/ets2/drive/assist", "/ets2/drive/plan", "/ets2/drive/lane", "/ets2/ground_truth/traffic",
                     "/ets2/ground_truth/ego/pose", "/ets2/vehicle/powertrain", "/ets2/planning/policy", "/ets2/game/events",
                     "/ets2/planning/activate"):
            self.assertIn(kept, topics)


class StartTest(unittest.TestCase):
    def start(self, profile, sensors=None, keys=None):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            keys = keys or (("sensor_recording_root",) if profile == "sensors" else ("recording_root",))
            (root / "bridge.local.json").write_text(json.dumps({key: str(root) for key in keys}), encoding="utf-8")
            started = []

            class Job:
                def popen(self, command, **kwargs):
                    started.append(command)
                    return type("Process", (), {"pid": 1234})()

            recording = bag_recording.BagRecording(root / "bridge.local.json", Job())
            recording.start(profile, sensors)
            status = dict(recording.status)
            recording.process = None  # nothing to stop
        self.assertEqual(len(started), 1)
        return started[0], status

    def test_state_profile(self):
        command, status = self.start("state")
        self.assertEqual(status["phase"], "recording")
        self.assertEqual(command, bag_recording.record_command(status["path"], "state", bag_recording.STATE_TOPICS))

    def test_sensors_profile(self):
        command, status = self.start("sensors", {"camera": True, "lidar": False})
        topics = command[command.index("--topics") + 1:]
        self.assertEqual(command, bag_recording.record_command(status["path"], "sensors", topics))
        self.assertEqual(topics[:len(bag_recording.STATE_TOPICS)], bag_recording.STATE_TOPICS)
        self.assertIn("/ets2/camera/C_FN/preview/image/compressed", topics)
        self.assertFalse(any(t.startswith("/ets2/lidar/") for t in topics))

    def test_sensors_lidar_records_compressed_range_and_beams(self):
        command, _ = self.start("sensors", {"camera": False, "lidar": True})
        topics = command[command.index("--topics") + 1:]
        for name in ("L_F", "L_PL", "L_PR"):
            self.assertIn(f"/ets2/lidar/{name}/range/compressed", topics)
            self.assertIn(f"/ets2/lidar/{name}/beams", topics)
            self.assertNotIn(f"/ets2/lidar/{name}/points", topics)
        self.assertFalse(any(t.startswith("/ets2/camera/") for t in topics))
        self.assertEqual(topics[:len(bag_recording.STATE_TOPICS)], bag_recording.STATE_TOPICS)

    def test_occupancy_outputs_are_state_topics(self):
        for topic in ("/ets2/perception/occupancy", "/ets2/perception/blocked_m"):
            self.assertIn(topic, bag_recording.STATE_TOPICS)
        self.assertNotIn("/ets2/perception/obstacles", bag_recording.STATE_TOPICS)

    def test_lidar_only_without_a_sensor_folder(self):
        # LiDAR is on by default, so the one button records it into recording_root (or the default folder).
        command, status = self.start("sensors", {"camera": False, "lidar": True}, keys=("recording_root",))
        self.assertEqual(status["phase"], "recording")
        self.assertIn("/ets2/lidar/L_F/range/compressed", command)

    def test_camera_needs_the_sensor_folder(self):
        with self.assertRaises(ValueError):
            self.start("sensors", {"camera": True, "lidar": True}, keys=("recording_root",))


class RecordButtonTest(unittest.TestCase):
    """The one button: what Controller._record hands the recorder for the sensors on at the press."""
    def press(self, sensors, relay=None, action="record_start", phase="running"):
        c = launcher.Controller.__new__(launcher.Controller)
        c.lock, c.logs = threading.Lock(), deque()
        c.state = {"phase": phase, "relay": relay or {}, "recording_error": ""}
        c.sensors = sensors
        calls = []

        class Recording:
            def start(self, profile, chosen):
                calls.append((profile, chosen))

            def stop(self):
                calls.append("stop")
        c.recording = Recording()
        c._record(action)
        return calls, c.state["recording_error"]

    def test_profile_follows_the_sensors(self):
        lidar = {"camera": False, "lidar": True}
        self.assertEqual(self.press(lidar)[0], [("sensors", lidar)])
        both = {"camera": True, "lidar": True}
        self.assertEqual(self.press(both)[0], [("sensors", both)])
        off = {"camera": False, "lidar": False}
        self.assertEqual(self.press(off)[0], [("state", off)])

    def test_truck_without_sensor_calibration_records_state(self):
        calls, _ = self.press({"camera": True, "lidar": True}, relay={"sensors": {"available": False}})
        self.assertEqual(calls, [("state", {"camera": False, "lidar": False})])

    def test_stop_and_not_before_the_bridge(self):
        self.assertEqual(self.press({"camera": False, "lidar": True}, action="record_stop")[0], ["stop"])
        calls, error = self.press({"camera": False, "lidar": True}, phase="connecting")
        self.assertEqual(calls, [])
        self.assertTrue(error)


if __name__ == "__main__":
    unittest.main()
