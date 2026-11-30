"""The launcher's assistance switches without the game or ROS: the planner's command line for each
choice, the remembered choices file, and a change applied while the assistance is not running.

Run: py -3 -m unittest discover -s tests/python -v
"""
from collections import deque
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import launcher  # noqa: E402


class PlannerCommandTest(unittest.TestCase):
    def test_switches(self):
        base = ["ros2", "run", "ets2_autonomy", "planner", "--stop-event", "E", "--ros-args",
                "-p", "path_file:=lane.json", "-p", "command:=true"]
        off = {"stops": False, "overtake_auto": False}
        self.assertEqual(launcher.planner_command("lane.json", off, "E"), base)
        self.assertEqual(launcher.planner_command("lane.json", {"stops": True, "overtake_auto": False}, "E"),
                         base + ["-p", "signals:=true", "-p", "barriers:=true", "-p", "destination_stop:=true"])
        self.assertEqual(launcher.planner_command("lane.json", {"stops": False, "overtake_auto": True}, "E"),
                         base + ["-p", "overtake_policy:=auto"])
        both = launcher.planner_command("lane.json", {"stops": True, "overtake_auto": True})
        self.assertNotIn("--stop-event", both)
        self.assertEqual(both[-2:], ["-p", "overtake_policy:=auto"])
        self.assertIn("destination_stop:=true", both)


class ChoicesFileTest(unittest.TestCase):
    def test_round_trip_and_bad_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            self.assertEqual(launcher.load_assist_choices(path), {"stops": False, "overtake_auto": False})  # no file
            self.assertEqual(launcher.save_assist_choices({"stops": True, "overtake_auto": False}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": True, "overtake_auto": False})
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), {"stops": True, "overtake_auto": False})
            path.write_text("{half", encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": False, "overtake_auto": False})
            path.write_text('{"stops": "yes", "overtake_auto": true}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": False, "overtake_auto": True})

    def test_not_in_the_relay_settings(self):
        self.assertEqual(launcher.CHOICES.name, "launcher.local.json")
        self.assertNotEqual(launcher.CHOICES.name, "bridge.local.json")


class ApplyChoicesTest(unittest.TestCase):
    def test_without_the_assistance_only_remembered(self):
        c = launcher.Controller.__new__(launcher.Controller)
        c.lock, c.logs, c.session_log = threading.Lock(), deque(maxlen=80), None
        c.planner = c.job = c.planner_path = c.planner_stop_event = None
        spawned = []
        c.spawn = lambda command, source, extra_flags=0: spawned.append(command)
        with tempfile.TemporaryDirectory() as directory:
            saved = launcher.CHOICES
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            try:
                c._apply_assist_choices(True, False)
                self.assertEqual(launcher.load_assist_choices(), {"stops": True, "overtake_auto": False})
            finally:
                launcher.CHOICES = saved
        self.assertEqual(spawned, [])
        self.assertEqual(list(c.logs), ["판단: 신호·차단기·목적지 정지 켬, 추월·복귀 자동 끔. 주행 보조가 켜질 때 적용합니다."])


if __name__ == "__main__":
    unittest.main()
