"""The launcher's assistance switches without the game or ROS: the planner's and drive_speed's
command lines for each choice (the learned policy only with its model file; the traffic rules switch's
junction speed cap on both; the wide junction turns trial on drive_speed alone; the engage mode, the
autopilot's offset and its destination stop), the remembered choices file, and a change applied while
the assistance runs or not.

Run: py -3 -m unittest discover -s tests/python -v
"""
from collections import deque
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import launcher  # noqa: E402

# The file's defaults besides the switches: the autopilot at +10 % (P1-15).
DRIVE_DEFAULTS = {"engage": "autopilot", "offset_unit": "percent", "offset_value": 10.0}


def full(**switches):
    """A whole choices dict: the switches given, the rest their defaults (the yard mode on, S43)."""
    return {"stops": False, "overtake_auto": False, "policy": "off", "junction_paths": False, "yard_auto": True, **DRIVE_DEFAULTS, **switches}


class PlannerCommandTest(unittest.TestCase):
    def test_switches(self):
        base = ["ros2", "run", "ets2_autonomy", "planner", "--stop-event", "E", "--ros-args",
                "-p", "path_file:=lane.json", "-p", "command:=true"]
        off = {"stops": False, "overtake_auto": False, "engage": "cruise"}
        self.assertEqual(launcher.planner_command("lane.json", off, "E"), base)
        stops = ["-p", "signals:=true", "-p", "barriers:=true", "-p", "destination_stop:=true",
                 "-p", "yields:=true", "-p", "turn_blinkers:=true", "-p", "toll_activate:=true",
                 "-p", "stop_signs:=true", "-p", "yield_junction_speed_cap:=true"]
        self.assertEqual(launcher.planner_command("lane.json", {"stops": True, "overtake_auto": False, "engage": "cruise"}, "E"), base + stops)
        self.assertEqual(launcher.planner_command("lane.json", {"stops": False, "overtake_auto": True, "engage": "cruise"}, "E"),
                         base + ["-p", "overtake_policy:=auto"])
        # The autopilot (the launcher's default) stops at the destination without the stop switch too, and only
        # once with it. A caller with the switches alone (apps/replay) gets them alone.
        self.assertEqual(launcher.planner_command("lane.json", full(), "E"), base + ["-p", "destination_stop:=true"])
        self.assertEqual(launcher.planner_command("lane.json", {"stops": True, "engage": "autopilot"}, "E"), base + stops)
        self.assertEqual(launcher.planner_command("lane.json", {"stops": False, "overtake_auto": False}, "E"), base)
        both = launcher.planner_command("lane.json", {"stops": True, "overtake_auto": True})
        self.assertNotIn("--stop-event", both)
        self.assertEqual(both[-2:], ["-p", "overtake_policy:=auto"])
        self.assertIn("destination_stop:=true", both)
        self.assertIn("yields:=true", both)
        self.assertIn("turn_blinkers:=true", both)
        self.assertIn("toll_activate:=true", both)
        self.assertIn("stop_signs:=true", both)
        self.assertIn("yield_junction_speed_cap:=true", both)
        # The wide junction turns are drive_speed's alone: the planner's command line does not change.
        self.assertEqual(launcher.planner_command("lane.json", {"stops": True, "overtake_auto": True, "junction_paths": True}), both)
        # Without the stop switch the planner gets none of them (its defaults are off): in particular
        # it never presses the game's Enter at a manual toll booth.
        self.assertFalse(any(a.startswith(("yields:=", "turn_blinkers:=", "toll_activate:=", "stop_signs:=", "yield_junction_speed_cap:="))
                             for a in launcher.planner_command("lane.json", off, "E")))
        # The speed limit preview and the junction speed cap are drive_speed's, not the planner's.
        self.assertFalse(any(a.startswith(("limit_preview:=", "junction_speed_cap:=", "junction_paths:=")) for a in both))

    def test_drive_speed_takes_the_speed_limit_preview(self):
        base = ["ros2", "run", "ets2_autonomy", "drive_speed", "--stop-event", "D", "--ros-args",
                "-p", "arm:=true", "-p", "engage:=cruise", "-p", "path_file:=lane.json",
                "-p", "acc_enabled:=true", "-p", "lcc_enabled:=true", "-p", "event_log:=disengage.jsonl"]
        off = {"stops": False, "overtake_auto": True, "engage": "cruise"}
        self.assertEqual(launcher.drive_speed_command("lane.json", off, "D", "disengage.jsonl"), base)
        self.assertEqual(launcher.drive_speed_command("lane.json", {"stops": True, "engage": "cruise"}, "D", "disengage.jsonl"),
                         base + ["-p", "limit_preview:=true", "-p", "junction_speed_cap:=true"])
        self.assertEqual(launcher.drive_speed_command("lane.json", {"junction_paths": True, "engage": "cruise"}, "D", "disengage.jsonl"),
                         base + ["-p", "junction_paths:=true"])
        self.assertEqual(launcher.drive_speed_command("lane.json", {"stops": True, "junction_paths": True, "engage": "cruise"}, "D", "disengage.jsonl"),
                         base + ["-p", "limit_preview:=true", "-p", "junction_speed_cap:=true", "-p", "junction_paths:=true"])
        self.assertNotIn("--stop-event", launcher.drive_speed_command("lane.json", off))
        # `ros2 param set` waits 10 s for the node (its default 1 s gave "Node not found", P1-8).
        self.assertEqual(launcher.limit_preview_command(True),
                         ["ros2", "param", "set", "--timeout", "10", "/ets2_drive_speed", "limit_preview", "true"])
        self.assertEqual(launcher.limit_preview_command(False)[-1], "false")
        self.assertEqual(launcher.drive_speed_parameter_command("junction_paths", True),
                         ["ros2", "param", "set", "--timeout", "10", "/ets2_drive_speed", "junction_paths", "true"])
        self.assertEqual(launcher.param_set_command("/ets2_relay", "camera_enabled", "false"),
                         ["ros2", "param", "set", "--timeout", "10", "/ets2_relay", "camera_enabled", "false"])
        self.assertEqual(launcher.drive_speed_parameter_command("junction_speed_cap", False)[-1], "false")
        # The trial's label, and the log's phrase only when it is on.
        self.assertEqual(launcher.JUNCTION_PATHS_NAME, "교차로에서 크게 돌기(시험)")
        self.assertNotIn("크게 돌기", launcher.describe_assist_choices({"stops": True}))
        self.assertTrue(launcher.describe_assist_choices({"junction_paths": True}).endswith(", 교차로에서 크게 돌기(시험) 켬"))

    def test_drive_speed_in_autopilot_mode(self):
        """The default: engage:=autopilot with the offset as two doubles (the one not chosen 0)."""
        base = ["ros2", "run", "ets2_autonomy", "drive_speed", "--stop-event", "D", "--ros-args",
                "-p", "arm:=true", "-p", "engage:=autopilot", "-p", "path_file:=lane.json",
                "-p", "acc_enabled:=true", "-p", "lcc_enabled:=true", "-p", "event_log:=disengage.jsonl"]
        self.assertEqual(launcher.drive_speed_command("lane.json", {}, "D", "disengage.jsonl"),
                         base + ["-p", "speed_offset_percent:=10.0", "-p", "speed_offset_kmh:=0.0"])
        self.assertEqual(launcher.drive_speed_command("lane.json", {"offset_unit": "kmh", "offset_value": 5}, "D", "disengage.jsonl"),
                         base + ["-p", "speed_offset_percent:=0.0", "-p", "speed_offset_kmh:=5.0"])
        self.assertEqual(launcher.drive_speed_command("lane.json", {"stops": True, "offset_value": 15}, "D", "disengage.jsonl"),
                         base + ["-p", "speed_offset_percent:=15.0", "-p", "speed_offset_kmh:=0.0",
                                 "-p", "limit_preview:=true", "-p", "junction_speed_cap:=true"])
        # An unknown mode is the autopilot.
        self.assertIn("engage:=autopilot", launcher.drive_speed_command("lane.json", {"engage": "fly"}))
        self.assertEqual(launcher.describe_drive_choices({}), "목적지 자율주행(정지에서도 켬), 목표 제한속도 +10%")
        self.assertEqual(launcher.describe_drive_choices({"offset_unit": "kmh", "offset_value": 7.5}), "목적지 자율주행(정지에서도 켬), 목표 제한속도 +7.5km/h")
        self.assertEqual(launcher.describe_drive_choices({"engage": "cruise"}), "크루즈 속도로 ACC·LCC(기존)")

    def test_offset_values(self):
        self.assertEqual(launcher.clean_offset("percent", 10), ("percent", 10.0))
        self.assertEqual(launcher.clean_offset("percent", "12.34"), ("percent", 12.3))
        self.assertEqual(launcher.clean_offset("percent", 70), ("percent", 50.0))     # drive_speed's range
        self.assertEqual(launcher.clean_offset("kmh", 45), ("kmh", 30.0))
        self.assertEqual(launcher.clean_offset("kmh", -3), ("kmh", 0.0))
        self.assertEqual(launcher.clean_offset("mph", 5), ("percent", 5.0))
        self.assertEqual(launcher.clean_offset("percent", "x"), ("percent", 10.0))
        self.assertEqual(launcher.clean_offset("percent", True), ("percent", 10.0))
        self.assertEqual(launcher.clean_offset("kmh", float("nan")), ("kmh", 10.0))
        self.assertEqual(launcher.offset_parameters({"offset_unit": "kmh", "offset_value": 8}),
                         [("speed_offset_percent", "0.0"), ("speed_offset_kmh", "8.0")])

    def test_route_destination_and_status(self):
        with tempfile.TemporaryDirectory() as directory:
            route = Path(directory) / "follow-lane.route.json"
            self.assertIsNone(launcher.route_destination(route))
            route.write_text('{"frame_id": "world", "unavailable": "no route", "detail": null}', encoding="utf-8")
            self.assertIs(launcher.route_destination(route), False)
            route.write_text('{"polyline": [[0, 0], [10, 0]], "goal": [10, 0]}', encoding="utf-8")
            self.assertIs(launcher.route_destination(route), True)
            route.write_text("{half", encoding="utf-8")
            self.assertIsNone(launcher.route_destination(route))
        self.assertEqual(launcher.assist_status("autopilot", 0, "", True), "자율주행 대기 중 · 게임에서 패드 LB+RT(서 있어도 됨) · 목적지 있음")
        self.assertEqual(launcher.assist_status("autopilot", 0, "manual", False),
                         "자율주행 대기 중 · 게임에서 패드 LB+RT(서 있어도 됨) · 목적지 없음(차로만 따라감) · 마지막 해제 manual")
        self.assertEqual(launcher.assist_status("autopilot", 3, "", None), "자율주행 중 · ACC 켜짐 · LCC 켜짐")
        self.assertEqual(launcher.assist_status("cruise", 2, "", None), "ACC 켜짐 · LCC 꺼짐")
        self.assertEqual(launcher.assist_status("cruise", 0, "", None, True), "크루즈 버튼 대기 중 · 게임에서 LB+RT · 해제되면 새 방식으로 다시 띄움")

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
                                 "교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속) 켬, 추월·복귀 자동 끔, 학습 정책 " + launcher.POLICY_NAMES[policy])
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
            off = full()
            self.assertEqual(launcher.load_assist_choices(path), off)  # no file
            self.assertEqual(launcher.save_assist_choices({"stops": True, "overtake_auto": False}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), full(stops=True))
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), full(stops=True))
            self.assertEqual(launcher.save_assist_choices({"stops": False, "overtake_auto": True, "policy": "shadow", "junction_paths": True}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), full(overtake_auto=True, policy="shadow", junction_paths=True))
            path.write_text("{half", encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), off)
            path.write_text('{"stops": "yes", "overtake_auto": true, "policy": "always", "junction_paths": 1, "engage": "fly"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), full(overtake_auto=True))
            # A file written before the policy switch, the wide turns trial and the autopilot existed.
            path.write_text('{"stops": true, "overtake_auto": false}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), full(stops=True))
            # An unknown policy is saved as off.
            launcher.save_assist_choices({"policy": "always"}, path)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["policy"], "off")
            # The engage mode and the offset (P1-15): kept; out of range clamped; a unit alone takes its default.
            launcher.save_assist_choices(full(engage="cruise", offset_unit="kmh", offset_value=12.5), path)
            self.assertEqual(launcher.load_assist_choices(path), full(engage="cruise", offset_unit="kmh", offset_value=12.5))
            path.write_text('{"offset_unit": "percent", "offset_value": 80}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), full(offset_value=50.0))
            path.write_text('{"offset_unit": "kmh"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), full(offset_unit="kmh", offset_value=10.0))
            path.write_text('{"offset_unit": "furlong", "offset_value": "fast"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), off)

    def test_not_in_the_relay_settings(self):
        self.assertEqual(launcher.CHOICES.name, "launcher.local.json")
        self.assertNotEqual(launcher.CHOICES.name, "bridge.local.json")


class FakeProcess:
    """What Controller.spawn returns, enough for the parameter sets: a pid, and poll() for drive_speed."""
    next_pid = 1000

    def __init__(self, running=True):
        FakeProcess.next_pid += 1
        self.pid, self.running = FakeProcess.next_pid, running

    def poll(self):
        return None if self.running else 1

    def wait(self, timeout=None):
        self.running = False
        return 0


def controller(spawned, drive=None, running=True):
    """A Controller without its worker thread, Windows objects or children: spawn records (command,
    source) and returns a FakeProcess."""
    c = launcher.Controller.__new__(launcher.Controller)
    c.lock, c.logs, c.session_log = threading.Lock(), deque(maxlen=80), None
    c.planner = c.planner_stop_event = None
    c.job, c.planner_path = (object(), Path("lane.json")) if running else (None, None)
    c.drive = drive
    c.drive_stop_event = type("Event", (), {"name": "D", "close": lambda self: None, "set": lambda self: None})()
    c.drive_restart, c.last_route = False, 0.0
    c.param_wanted, c.param_pids = {}, {}
    c.yard_export, c.yard_game_version, c.yard_export_args = None, "", None
    def spawn(command, source, extra_flags=0):
        spawned.append((command, source))
        return FakeProcess()
    c.spawn = spawn
    return c


def finish_parameter_sets(c, lines, now=0.0):
    """Every `ros2 param set` in flight ends with these output lines."""
    for pid in list(c.param_pids):
        c.param_wanted[c.param_pids[pid]]["lines"].extend(lines)
        c._param_set_done(pid, now)


class ApplyChoicesTest(unittest.TestCase):
    def test_without_the_assistance_only_remembered(self):
        c = launcher.Controller.__new__(launcher.Controller)
        c.lock, c.logs, c.session_log = threading.Lock(), deque(maxlen=80), None
        c.planner = c.job = c.planner_path = c.planner_stop_event = c.drive = None
        c.param_wanted, c.param_pids = {}, {}
        c.assist_choices = {"stops": False, "overtake_auto": False, "policy": "off"}
        spawned = []
        c.spawn = lambda command, source, extra_flags=0: spawned.append(command)
        with tempfile.TemporaryDirectory() as directory:
            saved = launcher.CHOICES
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            try:
                c._apply_assist_choices(True, False)
                self.assertEqual(launcher.load_assist_choices(), full(stops=True))
                c._apply_assist_choices(False, False, "command")
                self.assertEqual(launcher.load_assist_choices(), full(policy="command"))
                c._apply_assist_choices(False, False, "command", True)
                self.assertEqual(launcher.load_assist_choices(), full(policy="command", junction_paths=True))
            finally:
                launcher.CHOICES = saved
        self.assertEqual(spawned, [])
        self.assertEqual(list(c.logs)[0], "판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속) 켬, 추월·복귀 자동 끔. 주행 보조가 켜질 때 적용합니다.")
        self.assertTrue(list(c.logs)[1].startswith("판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속) 끔, 추월·복귀 자동 끔, 학습 정책 차선 변경에 적용"))
        self.assertTrue(list(c.logs)[2].endswith(", 교차로에서 크게 돌기(시험) 켬. 주행 보조가 켜질 때 적용합니다."))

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
        launcher.StopEvent = lambda name: type("Event", (), {"name": "E", "close": lambda self: None, "set": lambda self: None})()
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
        self.assertEqual(list(c.logs), ["판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속) 끔, 추월·복귀 자동 끔, 학습 정책 기록만(섀도 모드). "
                                          "판단 노드를 다시 시작했습니다."])

    def test_the_stop_switch_while_running_sets_drive_speeds_preview(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c.assist_choices = {"stops": False, "overtake_auto": False, "policy": "off"}
        saved_event = launcher.StopEvent
        launcher.StopEvent = lambda name: type("Event", (), {"name": "E", "close": lambda self: None, "set": lambda self: None})()
        ok = ["2026 [RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port7000", "Set parameter successful"]
        with tempfile.TemporaryDirectory() as directory:
            saved = launcher.CHOICES
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            try:
                c._apply_assist_choices(True, False)
                finish_parameter_sets(c, ok)
                # The overtaking switch alone: the planner only.
                c._apply_assist_choices(True, True)
                c._apply_assist_choices(False, True)
                finish_parameter_sets(c, ok)
                # drive_speed gone (the assistance stopped since): nothing to set.
                c.drive = FakeProcess(running=False)
                c._apply_assist_choices(True, True)
            finally:
                launcher.CHOICES, launcher.StopEvent = saved, saved_event
        self.assertEqual([source for _, source in spawned], ["planner", "param", "param", "planner", "planner", "param", "param", "planner"])
        self.assertEqual(spawned[1][0], launcher.limit_preview_command(True))
        self.assertEqual(spawned[2][0], launcher.drive_speed_parameter_command("junction_speed_cap", True))
        self.assertIn("stop_signs:=true", spawned[0][0])
        self.assertIn("yield_junction_speed_cap:=true", spawned[0][0])
        self.assertEqual(spawned[5][0], launcher.limit_preview_command(False))
        self.assertEqual(spawned[6][0], launcher.drive_speed_parameter_command("junction_speed_cap", False))
        logs = list(c.logs)
        self.assertTrue(logs[0].endswith("판단 노드를 다시 시작했습니다. 주행 노드에 제한속도 예고·교차로 감속 켜기를 보냈습니다."))
        # Each set's outcome in the log.
        self.assertEqual(logs[1:3], ["param: 주행 노드 limit_preview=true 설정함.", "param: 주행 노드 junction_speed_cap=true 설정함."])
        self.assertTrue(logs[3].endswith("판단 노드를 다시 시작했습니다."))
        self.assertTrue(logs[4].endswith("주행 노드에 제한속도 예고·교차로 감속 끄기를 보냈습니다."))
        self.assertEqual(logs[5:7], ["param: 주행 노드 limit_preview=false 설정함.", "param: 주행 노드 junction_speed_cap=false 설정함."])
        self.assertTrue(logs[7].endswith("판단 노드를 다시 시작했습니다."))
        self.assertEqual(c.param_wanted, {})

    def test_the_wide_turns_switch_while_running_sets_drive_speed_only(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c.assist_choices = {"stops": True, "overtake_auto": False, "policy": "off", "junction_paths": False}
        saved_event = launcher.StopEvent
        launcher.StopEvent = lambda name: type("Event", (), {"name": "E", "close": lambda self: None, "set": lambda self: None})()
        ok = ["Set parameter successful"]
        with tempfile.TemporaryDirectory() as directory:
            saved = launcher.CHOICES
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            try:
                # The trial alone: drive_speed's parameter, the planner left running.
                c._apply_assist_choices(True, False, "off", True)
                self.assertTrue(launcher.load_assist_choices()["junction_paths"])
                finish_parameter_sets(c, ok)
                c._apply_assist_choices(True, False, "off", False)
                finish_parameter_sets(c, ok)
                # With the overtaking switch too: the planner restarts as well.
                c._apply_assist_choices(True, True, "off", True)
                finish_parameter_sets(c, ok)
                # drive_speed gone: nothing to set.
                c.drive = FakeProcess(running=False)
                c._apply_assist_choices(True, True, "off", False)
            finally:
                launcher.CHOICES, launcher.StopEvent = saved, saved_event
        self.assertEqual([source for _, source in spawned], ["param", "param", "planner", "param"])
        self.assertEqual(spawned[0][0], launcher.drive_speed_parameter_command("junction_paths", True))
        self.assertEqual(spawned[1][0], launcher.drive_speed_parameter_command("junction_paths", False))
        self.assertNotIn("junction_paths:=true", spawned[2][0])
        logs = [line for line in c.logs if not line.startswith("param: ")]
        self.assertEqual(logs[0], "판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속) 켬, 추월·복귀 자동 끔, "
                                  "교차로에서 크게 돌기(시험) 켬. 주행 노드에 교차로에서 크게 돌기(시험) 켜기를 보냈습니다.")
        self.assertTrue(logs[1].endswith("주행 노드에 교차로에서 크게 돌기(시험) 끄기를 보냈습니다."))
        self.assertTrue(logs[2].endswith("판단 노드를 다시 시작했습니다. 주행 노드에 교차로에서 크게 돌기(시험) 켜기를 보냈습니다."))
        self.assertEqual(logs[3], "판단: 교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속) 켬, 추월·복귀 자동 켬. "
                                  "주행 노드가 떠 있지 않아 다음에 띄울 때 적용합니다.")


# The engage mode and the autopilot's offset (P1-15): remembered; while the assistance runs a new offset is
# set on drive_speed (two doubles), a new mode restarts drive_speed (now, or once the relay reports it
# released) and the planner (the autopilot's destination stop).
class DriveChoicesTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.saved, self.saved_event = launcher.CHOICES, launcher.StopEvent
        launcher.CHOICES = Path(self.directory.name) / "launcher.local.json"
        launcher.StopEvent = lambda name: type("Event", (), {"name": "E", "close": lambda self: None, "set": lambda self: None})()

    def tearDown(self):
        launcher.CHOICES, launcher.StopEvent = self.saved, self.saved_event
        self.directory.cleanup()

    def relay(self, c, axes):
        c.state = {"relay": {"drive": {"armed": bool(axes), "axes": axes, "reason": ""}}}
        c.last_relay = time.monotonic()

    def test_without_the_assistance_only_remembered(self):
        spawned = []
        c = controller(spawned, running=False)
        c.assist_choices = full()
        c._apply_drive_choices("cruise", "percent", 10)
        self.assertEqual(launcher.load_assist_choices(), full(engage="cruise"))
        c._apply_drive_choices("autopilot", "kmh", 99)
        self.assertEqual(launcher.load_assist_choices(), full(offset_unit="kmh", offset_value=30.0))
        self.assertEqual(spawned, [])
        self.assertEqual(list(c.logs), ["주행 방식: 크루즈 속도로 ACC·LCC(기존). 주행 보조가 켜질 때 적용합니다.",
                                        "주행 방식: 목적지 자율주행(정지에서도 켬), 목표 제한속도 +30km/h. 주행 보조가 켜질 때 적용합니다."])

    def test_a_new_offset_is_set_on_drive_speed(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c.assist_choices = full()
        c._apply_drive_choices("autopilot", "kmh", 5)
        self.assertEqual([command for command, _ in spawned],
                         [launcher.param_set_command("/ets2_drive_speed", "speed_offset_percent", "0.0"),
                          launcher.param_set_command("/ets2_drive_speed", "speed_offset_kmh", "5.0")])
        self.assertTrue(list(c.logs)[-1].endswith("주행 노드에 목표 속도를 보냈습니다."))
        finish_parameter_sets(c, ["Set parameter successful"])
        self.assertIn("param: 주행 노드 speed_offset_kmh=5.0 설정함.", list(c.logs))
        # The same values again (the spin box left without a change): nothing sent.
        spawned.clear()
        c._apply_drive_choices("autopilot", "kmh", 5.0)
        self.assertEqual(spawned, [])
        # Cruise mode does not use it: remembered, not sent.
        c.assist_choices = full(engage="cruise")
        c._apply_drive_choices("cruise", "percent", 20)
        self.assertEqual(spawned, [])

    def test_a_new_mode_restarts_drive_speed_once_released(self):
        spawned = []
        old = FakeProcess()
        c = controller(spawned, drive=old)
        c.assist_choices = full()
        self.relay(c, 3)                      # armed: wait for the release
        c._apply_drive_choices("cruise", "percent", 10)
        self.assertEqual([source for _, source in spawned], ["planner"])
        self.assertNotIn("destination_stop:=true", spawned[0][0])
        self.assertTrue(c.drive_restart)
        self.assertTrue(list(c.logs)[-1].endswith("주행 보조가 켜져 있어 해제되면 주행 노드를 새 방식으로 다시 띄웁니다."))
        c._restart_drive_if_released()
        self.assertEqual(len(spawned), 1)
        self.relay(c, 0)                      # released
        c._restart_drive_if_released()
        self.assertEqual([source for _, source in spawned], ["planner", "drive"])
        self.assertIn("engage:=cruise", spawned[1][0])
        self.assertFalse(old.running)
        self.assertFalse(c.drive_restart)
        # Back to the autopilot while nothing is armed: at once, the planner with the destination stop.
        c._apply_drive_choices("autopilot", "percent", 10)
        self.assertEqual([source for _, source in spawned], ["planner", "drive", "planner", "drive"])
        self.assertIn("destination_stop:=true", spawned[2][0])
        self.assertIn("engage:=autopilot", spawned[3][0])
        self.assertIn("speed_offset_percent:=10.0", spawned[3][0])
        self.assertTrue(list(c.logs)[-1].endswith("주행 노드와 판단 노드를 새 방식으로 다시 띄웠습니다."))
        # No fresh relay report: counted as armed (wait).
        c.last_relay = time.monotonic() - 10
        c._apply_drive_choices("cruise", "percent", 10)
        self.assertTrue(c.drive_restart)


# A `ros2 param set` that fails (P1-8: "Node not found" right after each start of the 2026-12-01 drives)
# is sent again, and the log says each outcome.
class ParameterSetTest(unittest.TestCase):
    def test_outcome_of_the_command_output(self):
        self.assertEqual(launcher.param_set_result(["x [RTPS_TRANSPORT_SHM Error] Failed init_port", "Set parameter successful"]), "ok")
        self.assertEqual(launcher.param_set_result(["Set parameter successful: because"]), "ok")
        self.assertEqual(launcher.param_set_result(["x [RTPS_TRANSPORT_SHM Error] Failed init_port", "Node not found"]), "Node not found")
        self.assertEqual(launcher.param_set_result(["Setting parameter failed: read only"]), "Setting parameter failed: read only")
        self.assertEqual(launcher.param_set_result(["Traceback (most recent call last):", "RuntimeError: Wait for service timed out"]),
                         "RuntimeError: Wait for service timed out")
        self.assertEqual(launcher.param_set_result(["2026 [RTPS_TRANSPORT_SHM Error] Failed init_port"]), "응답 없음")
        self.assertEqual(launcher.param_set_result([]), "응답 없음")

    def test_a_failed_set_is_sent_again_until_it_takes(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "junction_speed_cap", True)
        self.assertEqual(spawned, [(launcher.drive_speed_parameter_command("junction_speed_cap", True), "param")])
        finish_parameter_sets(c, ["Node not found"], now=100.0)
        self.assertEqual(list(c.logs)[-1], "param: 주행 노드 junction_speed_cap=true 설정 실패(Node not found). 2초 뒤 다시 보냅니다(1/3).")
        c._send_parameters(101.9)
        self.assertEqual(len(spawned), 1)                                      # not yet
        c._send_parameters(102.0)
        self.assertEqual(len(spawned), 2)
        self.assertEqual(spawned[1][0], spawned[0][0])
        finish_parameter_sets(c, ["Set parameter successful"], now=103.0)
        self.assertEqual(list(c.logs)[-1], "param: 주행 노드 junction_speed_cap=true 설정함(2번째 시도).")
        self.assertEqual(c.param_wanted, {})
        c._send_parameters(200.0)
        self.assertEqual(len(spawned), 2)

    def test_three_tries_then_it_says_so(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "limit_preview", False)
        for k in range(3):
            finish_parameter_sets(c, ["Node not found"], now=10.0 * k)
            c._send_parameters(10.0 * k + 2)
        self.assertEqual(len(spawned), 3)
        self.assertEqual(list(c.logs)[-1], "param: 주행 노드 limit_preview=false 설정 실패(Node not found). 3번 보냈습니다. "
                                           "스위치를 다시 눌러 주세요(param.log, drive.log).")
        self.assertEqual(c.param_wanted, {})

    def test_a_newer_value_waits_for_the_set_in_flight(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "junction_paths", True)
        c._want_parameter("/ets2_drive_speed", "junction_paths", False)        # the switch pressed again at once
        self.assertEqual(len(spawned), 1)                                      # never two sets of one parameter at once
        finish_parameter_sets(c, ["Set parameter successful"], now=5.0)
        self.assertEqual(list(c.logs)[-1], "param: 주행 노드 junction_paths=true 설정함, 새 값 false을 보냅니다.")
        self.assertEqual(spawned[1][0], launcher.drive_speed_parameter_command("junction_paths", False))
        finish_parameter_sets(c, ["Set parameter successful"], now=6.0)
        self.assertEqual(list(c.logs)[-1], "param: 주행 노드 junction_paths=false 설정함.")

    def test_dropped_when_drive_speed_is_gone(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "limit_preview", True)
        finish_parameter_sets(c, ["Node not found"], now=0.0)
        c.drive = FakeProcess(running=False)
        c._send_parameters(5.0)
        self.assertEqual(len(spawned), 1)
        self.assertEqual(list(c.logs)[-1], "param: 주행 노드가 없어 limit_preview=true 설정을 그만둡니다.")
        self.assertEqual(c.param_wanted, {})

    def test_the_output_lines_reach_the_set_through_observe(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c.lines = launcher.queue.Queue()
        c._want_parameter("/ets2_drive_speed", "limit_preview", True)
        pid = next(iter(c.param_pids))
        for line in ("x [RTPS_TRANSPORT_SHM Error] Failed init_port", "Set parameter successful", None):
            c.lines.put(("param", pid, line))
        # _observe's start: only the parameter lines (the rest of it needs the relay and the rest).
        c.relay = c.foxglove = c.follow = c.sensor_change = c.hud = c.occupancy = c.map_files = None
        c.recording, c.desired = None, False
        c.relay_restart = False
        c.state = {"relay": {}}
        c._observe()
        self.assertEqual(list(c.logs)[-1], "param: 주행 노드 limit_preview=true 설정함.")


# The relay's first 1 Hz lines show its defaults (sensors on) before it reads its command line's
# choice: the launcher sends no camera/lidar set then (the 2026-12-01 drives: an unneeded set right
# after each start, which then failed with "Node not found").
class SensorSetTest(unittest.TestCase):
    def sensor_controller(self, spawned):
        c = controller(spawned)
        c.relay, c.relay_restart, c.sensor_change = FakeProcess(), False, None
        c.sensors, c.sensor_tries, c.sensor_try_at = {"camera": False, "lidar": False}, 0, 0.0
        c.state = {"relay": {"sensors": {"enabled": {"camera": True, "lidar": True}}}}
        return c

    def test_not_on_the_relays_first_lines(self):
        spawned = []
        c = self.sensor_controller(spawned)
        c.last_relay = c.relay_reported_at = 1000.0
        c._apply_sensors(1000.5)
        c._apply_sensors(1002.9)
        self.assertEqual(spawned, [])
        c.last_relay = 1003.0
        c._apply_sensors(1003.0)
        self.assertEqual(spawned, [(launcher.param_set_command("/ets2_relay", "camera_enabled", "false"), "param")])
        # No line from this relay yet: nothing.
        spawned.clear()
        c = self.sensor_controller(spawned)
        c.last_relay, c.relay_reported_at = 1000.0, None
        c._apply_sensors(1000.5)
        self.assertEqual(spawned, [])


# drive_speed's yard mode (S43): the switch (on by default, remembered), its parameters on drive_speed's command line
# in autopilot mode, the game's exe version, the library export, the switch set on the running node.
class YardModeTest(unittest.TestCase):
    def test_command_line_and_library(self):
        base = launcher.drive_speed_command("lane.json", {}, "D", "disengage.jsonl")
        with_yard = launcher.drive_speed_command("lane.json", {}, "D", "disengage.jsonl", Path("yards"), "1.62.3.3")
        self.assertEqual(with_yard, base + ["-p", "yard:=true", "-p", "yard_library:=yards", "-p", "yard_game_version:=1.62.3.3"])
        off = launcher.drive_speed_command("lane.json", {"yard_auto": False}, "D", "disengage.jsonl", Path("yards"))
        self.assertEqual(off[len(base):], ["-p", "yard:=false", "-p", "yard_library:=yards"])   # the version unknown: none
        cruise = launcher.drive_speed_command("lane.json", {"engage": "cruise"}, "D", "disengage.jsonl", Path("yards"), "1.62.3.3")
        self.assertFalse(any(part.startswith("yard") for part in cruise))
        self.assertEqual(launcher.YARD_LIBRARY, ROOT / "bridge" / "recordings" / "yards")
        self.assertEqual(launcher.yard_export_command("dotnet.exe", "p.dll", "G", "R"), ["dotnet.exe", "p.dll", "--game", "G", "--export-yard-library", "R"])
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.assertFalse(launcher.yard_library_ready(root, "1.62.3.3"))
            (root / "1.62.3.3").mkdir()
            self.assertFalse(launcher.yard_library_ready(root, "1.62.3.3"))
            (root / "1.62.3.3" / "index.json").write_text("{}", encoding="utf-8")
            self.assertTrue(launcher.yard_library_ready(root, "1.62.3.3"))
            self.assertFalse(launcher.yard_library_ready(root, ""))
            self.assertEqual(launcher.game_file_version(root), "")   # no exe there
        # The log's phrase only when the switch is off.
        self.assertNotIn(launcher.YARD_AUTO_NAME, launcher.describe_assist_choices({}))
        self.assertIn(launcher.YARD_AUTO_NAME, launcher.describe_assist_choices({"yard_auto": False}))

    def test_remembered(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            self.assertTrue(launcher.load_assist_choices(path)["yard_auto"])
            launcher.save_assist_choices(full(yard_auto=False), path)
            self.assertFalse(launcher.load_assist_choices(path)["yard_auto"])
            path.write_text('{"yard_auto": "no"}', encoding="utf-8")
            self.assertTrue(launcher.load_assist_choices(path)["yard_auto"])

    def test_the_switch_while_running_sets_drive_speed_only(self):
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c.assist_choices = full()
        with tempfile.TemporaryDirectory() as directory:
            saved = launcher.CHOICES
            launcher.CHOICES = Path(directory) / "launcher.local.json"
            try:
                c._apply_assist_choices(False, False, "off", False, False)
                self.assertFalse(launcher.load_assist_choices()["yard_auto"])
                finish_parameter_sets(c, ["Set parameter successful"])
                c._apply_assist_choices(False, False, "off", False, None)   # unchanged
                self.assertFalse(launcher.load_assist_choices()["yard_auto"])
            finally:
                launcher.CHOICES = saved
        self.assertEqual(spawned[0], (launcher.drive_speed_parameter_command("yard", False), "param"))
        self.assertEqual(len([1 for _, source in spawned if source == "param"]), 1)


if __name__ == "__main__":
    unittest.main()
