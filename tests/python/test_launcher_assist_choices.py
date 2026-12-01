"""The launcher's assistance switches without the game or ROS: the planner's and drive_speed's
command lines for each choice (the learned policy only with its model file; the traffic rules switch's
junction speed cap on both; the wide junction turns trial on drive_speed alone), the remembered choices
file, and a change applied while the assistance runs or not.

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
                                 "-p", "stop_signs:=true", "-p", "yield_junction_speed_cap:=true"])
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
        off = {"stops": False, "overtake_auto": True}
        self.assertEqual(launcher.drive_speed_command("lane.json", off, "D", "disengage.jsonl"), base)
        self.assertEqual(launcher.drive_speed_command("lane.json", {"stops": True}, "D", "disengage.jsonl"),
                         base + ["-p", "limit_preview:=true", "-p", "junction_speed_cap:=true"])
        self.assertEqual(launcher.drive_speed_command("lane.json", {"junction_paths": True}, "D", "disengage.jsonl"),
                         base + ["-p", "junction_paths:=true"])
        self.assertEqual(launcher.drive_speed_command("lane.json", {"stops": True, "junction_paths": True}, "D", "disengage.jsonl"),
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
            off = {"stops": False, "overtake_auto": False, "policy": "off", "junction_paths": False}
            self.assertEqual(launcher.load_assist_choices(path), off)  # no file
            self.assertEqual(launcher.save_assist_choices({"stops": True, "overtake_auto": False}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": True, "overtake_auto": False, "policy": "off", "junction_paths": False})
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")),
                             {"stops": True, "overtake_auto": False, "policy": "off", "junction_paths": False})
            self.assertEqual(launcher.save_assist_choices({"stops": False, "overtake_auto": True, "policy": "shadow", "junction_paths": True}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": False, "overtake_auto": True, "policy": "shadow", "junction_paths": True})
            path.write_text("{half", encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), off)
            path.write_text('{"stops": "yes", "overtake_auto": true, "policy": "always", "junction_paths": 1}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": False, "overtake_auto": True, "policy": "off", "junction_paths": False})
            # A file written before the policy switch and the wide turns trial existed.
            path.write_text('{"stops": true, "overtake_auto": false}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {"stops": True, "overtake_auto": False, "policy": "off", "junction_paths": False})
            # An unknown policy is saved as off.
            launcher.save_assist_choices({"policy": "always"}, path)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["policy"], "off")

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
    c.param_wanted, c.param_pids = {}, {}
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
                self.assertEqual(launcher.load_assist_choices(), {"stops": True, "overtake_auto": False, "policy": "off", "junction_paths": False})
                c._apply_assist_choices(False, False, "command")
                self.assertEqual(launcher.load_assist_choices(), {"stops": False, "overtake_auto": False, "policy": "command", "junction_paths": False})
                c._apply_assist_choices(False, False, "command", True)
                self.assertEqual(launcher.load_assist_choices(), {"stops": False, "overtake_auto": False, "policy": "command", "junction_paths": True})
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


if __name__ == "__main__":
    unittest.main()
