"""The launcher's assistance switches without the game or ROS: the planner's command line for each
choice (the learned policy only with its model file), the remembered choices file, and a change
applied while the assistance is not running.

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
                         base + ["-p", "signals:=true", "-p", "barriers:=true", "-p", "destination_stop:=true",
                                 "-p", "yields:=true", "-p", "turn_blinkers:=true", "-p", "toll_activate:=true",
                                 "-p", "stop_signs:=true"])
        self.assertEqual(launcher.planner_command("lane.json", {"stops": False, "overtake_auto": True}, "E"),
                         base + ["-p", "overtake_policy:=auto"])
        both = launcher.planner_command("lane.json", {"stops": True, "overtake_auto": True})
        self.assertNotIn("--stop-event", both)
        self.assertEqual(both[-2:], ["-p", "overtake_policy:=auto"])
        self.assertIn("destination_stop:=true", both)
        self.assertIn("yields:=true", both)
        self.assertIn("turn_blinkers:=true", both)
        self.assertIn("toll_activate:=true", both)
        self.assertIn("stop_signs:=true", both)
        # Without the stop switch the planner gets none of them (its defaults are off): in particular
        # it never presses the game's Enter at a manual toll booth.
        self.assertFalse(any(a.startswith(("yields:=", "turn_blinkers:=", "toll_activate:=", "stop_signs:="))
                             for a in launcher.planner_command("lane.json", off, "E")))
        # The speed limit preview is drive_speed's, not the planner's.
        self.assertFalse(any(a.startswith("limit_preview:=") for a in both))

    def test_drive_speed_takes_the_speed_limit_preview(self):
        base = ["ros2", "run", "ets2_autonomy", "drive_speed", "--stop-event", "D", "--ros-args",
                "-p", "arm:=true", "-p", "engage:=cruise", "-p", "path_file:=lane.json",
                "-p", "acc_enabled:=true", "-p", "lcc_enabled:=true", "-p", "event_log:=disengage.jsonl"]
        off = {"stops": False, "overtake_auto": True}
        self.assertEqual(launcher.drive_speed_command("lane.json", off, "D", "disengage.jsonl"), base)
        self.assertEqual(launcher.drive_speed_command("lane.json", {"stops": True}, "D", "disengage.jsonl"),
                         base + ["-p", "limit_preview:=true"])
        self.assertNotIn("--stop-event", launcher.drive_speed_command("lane.json", off))
        self.assertEqual(launcher.limit_preview_command(True),
                         ["ros2", "param", "set", "/ets2_drive_speed", "limit_preview", "true"])
        self.assertEqual(launcher.limit_preview_command(False)[-1], "false")

    def test_policy_only_with_the_model_file(self):
        base = launcher.planner_command("lane.json", {"stops": False, "overtake_auto": False}, "E")
        with tempfile.TemporaryDirectory() as directory:
            model = Path(directory) / "policy-lane.onnx"
            for policy in ("shadow", "command"):
                choices = {"stops": False, "overtake_auto": False, "policy": policy}
                # No file: the planner starts without the policy.
                self.assertEqual(launcher.planner_command("lane.json", choices, "E", policy_model=model), base)
                self.assertIn("모델 파일이 없어", launcher.describe_assist_choices(choices, policy_model=model))
            model.write_bytes(b"onnx")
            for policy in ("shadow", "command"):
                choices = {"stops": True, "overtake_auto": False, "policy": policy}
                command = launcher.planner_command("lane.json", choices, "E", policy_model=model)
                self.assertEqual(command[-4:], ["-p", "policy:=" + policy, "-p", "policy_model:=" + str(model)])
                self.assertIn("signals:=true", command)
                self.assertEqual(launcher.describe_assist_choices(choices, policy_model=model),
                                 "교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고) 켬, 추월·복귀 자동 끔, 학습 정책 " + launcher.POLICY_NAMES[policy])
            off = {"stops": False, "overtake_auto": False, "policy": "off"}
            self.assertEqual(launcher.planner_command("lane.json", off, "E", policy_model=model), base)
        # Labels shown; the stored values stay off/shadow/command.
        self.assertEqual(launcher.POLICY_NAMES, {"off": "끔", "shadow": "기록만(섀도 모드)", "command": "차선 변경에 적용"})
        # The default model path is the repository's apps/learn/models/policy-lane.onnx.
        self.assertEqual(launcher.POLICY_MODEL, ROOT / "apps" / "learn" / "models" / "policy-lane.onnx")


class ChoicesFileTest(unittest.TestCase):
    def test_round_trip_and_bad_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            off = {"stops": False, "overtake_auto": False, "policy": "off"}
            self.assertEqual(launcher.load_assist_choices(path), off)  # no file
            self.assertEqual(launcher.save_assist_choices({"stops": True, "overtake_auto": False}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": True, "overtake_auto": False, "policy": "off"})
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), {"stops": True, "overtake_auto": False, "policy": "off"})
            self.assertEqual(launcher.save_assist_choices({"stops": False, "overtake_auto": True, "policy": "shadow"}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": False, "overtake_auto": True, "policy": "shadow"})
            path.write_text("{half", encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), off)
            path.write_text('{"stops": "yes", "overtake_auto": true, "policy": "always"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": False, "overtake_auto": True, "policy": "off"})
            # A file written before the policy switch existed.
            path.write_text('{"stops": true, "overtake_auto": false}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": True, "overtake_auto": False, "policy": "off"})
            # An unknown policy is saved as off.
            launcher.save_assist_choices({"policy": "always"}, path)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["policy"], "off")

    def test_not_in_the_relay_settings(self):
        self.assertEqual(launcher.CHOICES.name, "launcher.local.json")
        self.assertNotEqual(launcher.CHOICES.name, "bridge.local.json")


class ApplyChoicesTest(unittest.TestCase):
    def test_without_the_assistance_only_remembered(self):
        c = launcher.Controller.__new__(launcher.Controller)
        c.lock, c.logs, c.session_log = threading.Lock(), deque(maxlen=80), None
        c.planner = c.job = c.planner_path = c.planner_stop_event = c.drive = None
        c.assist_choices = {"stops": False, "overtake_auto": False, "policy": "off"}
        spawned = []
        c.spawn = lambda command, source, extra_flags=0: spawned.append(command)
        with tempfile.TemporaryDirectory() as directory:
            saved = launcher.CHOICES
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            try:
                c._apply_assist_choices(True, False)
                self.assertEqual(launcher.load_assist_choices(), {"stops": True, "overtake_auto": False, "policy": "off"})
                c._apply_assist_choices(False, False, "command")
                self.assertEqual(launcher.load_assist_choices(), {"stops": False, "overtake_auto": False, "policy": "command"})
            finally:
                launcher.CHOICES = saved
        self.assertEqual(spawned, [])
        self.assertEqual(list(c.logs)[0], "판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고) 켬, 추월·복귀 자동 끔. 주행 보조가 켜질 때 적용합니다.")
        self.assertTrue(list(c.logs)[1].startswith("판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고) 끔, 추월·복귀 자동 끔, 학습 정책 차선 변경에 적용"))

    def test_while_running_only_the_planner_restarts_with_the_policy(self):
        c = launcher.Controller.__new__(launcher.Controller)
        c.lock, c.logs, c.session_log = threading.Lock(), deque(maxlen=80), None
        c.planner = c.planner_stop_event = None
        c.job, c.planner_path = object(), Path("lane.json")
        # drive_speed runs; the stop switch stays off, so it is not touched.
        c.drive = type("Process", (), {"poll": lambda self: None})()
        c.assist_choices = {"stops": False, "overtake_auto": False, "policy": "off"}
        spawned = []
        c.spawn = lambda command, source, extra_flags=0: spawned.append((command, source))
        saved_event = launcher.StopEvent
        launcher.StopEvent = lambda name: type("Event", (), {"name": "E", "close": lambda self: None})()
        with tempfile.TemporaryDirectory() as directory:
            saved, saved_model = launcher.CHOICES, launcher.POLICY_MODEL
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            launcher.POLICY_MODEL = Path(directory) / "policy-lane.onnx"
            launcher.POLICY_MODEL.write_bytes(b"onnx")
            try:
                c._apply_assist_choices(False, False, "shadow")
            finally:
                launcher.CHOICES, launcher.POLICY_MODEL, launcher.StopEvent = saved, saved_model, saved_event
            self.assertEqual(len(spawned), 1)
            command, source = spawned[0]
            self.assertEqual(source, "planner")
            self.assertIn("policy:=shadow", command)
            self.assertIn("policy_model:=" + str(Path(directory) / "policy-lane.onnx"), command)
        self.assertEqual(list(c.logs), ["판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고) 끔, 추월·복귀 자동 끔, 학습 정책 기록만(섀도 모드). "
                                          "판단 노드를 다시 시작했습니다."])

    def test_the_stop_switch_while_running_sets_drive_speeds_preview(self):
        c = launcher.Controller.__new__(launcher.Controller)
        c.lock, c.logs, c.session_log = threading.Lock(), deque(maxlen=80), None
        c.planner = c.planner_stop_event = None
        c.job, c.planner_path = object(), Path("lane.json")
        c.drive = type("Process", (), {"poll": lambda self: None})()
        c.assist_choices = {"stops": False, "overtake_auto": False, "policy": "off"}
        spawned = []
        c.spawn = lambda command, source, extra_flags=0: spawned.append((command, source))
        saved_event = launcher.StopEvent
        launcher.StopEvent = lambda name: type("Event", (), {"name": "E", "close": lambda self: None})()
        with tempfile.TemporaryDirectory() as directory:
            saved = launcher.CHOICES
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            try:
                c._apply_assist_choices(True, False)
                # The overtaking switch alone: the planner only.
                c._apply_assist_choices(True, True)
                c._apply_assist_choices(False, True)
                # drive_speed gone (the assistance stopped since): nothing to set.
                c.drive = type("Process", (), {"poll": lambda self: 1})()
                c._apply_assist_choices(True, True)
            finally:
                launcher.CHOICES, launcher.StopEvent = saved, saved_event
        self.assertEqual([source for _, source in spawned], ["planner", "param", "planner", "planner", "param", "planner"])
        self.assertEqual(spawned[1][0], launcher.limit_preview_command(True))
        self.assertIn("stop_signs:=true", spawned[0][0])
        self.assertEqual(spawned[4][0], launcher.limit_preview_command(False))
        logs = list(c.logs)
        self.assertTrue(logs[0].endswith("판단 노드를 다시 시작했습니다. 주행 노드에 제한속도 예고 켜기를 보냈습니다."))
        self.assertTrue(logs[1].endswith("판단 노드를 다시 시작했습니다."))
        self.assertTrue(logs[2].endswith("주행 노드에 제한속도 예고 끄기를 보냈습니다."))
        self.assertTrue(logs[3].endswith("판단 노드를 다시 시작했습니다."))


if __name__ == "__main__":
    unittest.main()
