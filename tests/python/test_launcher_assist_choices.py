"""The launcher's assistance switches without the game or ROS: the planner's and drive_speed's
command lines for each choice (the learned policy only with its model file; the traffic rules switch's
junction speed cap on both; the wide junction turns trial on drive_speed alone; the engage mode, the
autopilot's offset and its destination stop), the remembered choices file, and a change applied while
the assistance runs or not. Only the values passed on and what is started are checked, never the Korean
labels or log sentences (docs/35, where tests are not written).

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 구성요소 시험  [launcher](../../apps/launcher/launcher.py)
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
    """A whole choices dict: the switches given, the rest off but the yard mode."""
    return {"stops": False, "overtake_auto": False, "policy": "off", "junction_paths": False, "turn_conflicts": False,
            "yard_auto": True, "zone_detour": False, "driving": "rules", **DRIVE_DEFAULTS, **switches}


# The user's choices when the main screen lost the switches (2026-12-08); a missing file or value reads as these.
USER = {"stops": True, "overtake_auto": True, "policy": "off", "junction_paths": True, "turn_conflicts": True,
        "yard_auto": True, "zone_detour": False, "engage": "autopilot", "offset_unit": "percent", "offset_value": 10.0, "driving": "rules"}


class PlannerCommandTest(unittest.TestCase):
    def test_switches(self):
        """운전 보조 선택에 따라 계획기 실행 옵션 구성"""
        base = ["ros2", "run", "ets2_autonomy", "planner", "--stop-event", "E", "--ros-args",
                "-p", "path_file:=lane.json", "-p", "command:=true", "-p", "yard_library:=" + str(launcher.YARD_LIBRARY)]
        off = {"stops": False, "overtake_auto": False, "engage": "cruise"}
        self.assertEqual(launcher.planner_command("lane.json", off, "E"), base)
        stops = ["-p", "signals:=true", "-p", "barriers:=true", "-p", "destination_stop:=true",
                 "-p", "turn_blinkers:=true", "-p", "toll_activate:=true",
                 "-p", "stop_signs:=true", "-p", "scene_junction_speed_cap:=true"]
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
        self.assertIn("turn_blinkers:=true", both)
        self.assertIn("toll_activate:=true", both)
        self.assertIn("stop_signs:=true", both)
        self.assertIn("scene_junction_speed_cap:=true", both)
        # The wide junction turns are drive_speed's alone: the planner's command line does not change.
        self.assertEqual(launcher.planner_command("lane.json", {"stops": True, "overtake_auto": True, "junction_paths": True}), both)
        # Without the stop switch the planner gets none of them (its defaults are off): in particular
        # it never presses the game's Enter at a manual toll booth.
        self.assertFalse(any(a.startswith(("turn_blinkers:=", "toll_activate:=", "stop_signs:=", "scene_junction_speed_cap:="))
                             for a in launcher.planner_command("lane.json", off, "E")))
        # The speed limit preview and the junction speed cap are drive_speed's, not the planner's.
        self.assertFalse(any(a.startswith(("limit_preview:=", "junction_speed_cap:=", "junction_paths:=")) for a in both))

    def test_drive_speed_takes_the_speed_limit_preview(self):
        """전방 제한속도 적용 설정을 속도 제어기에 전달"""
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
        # The log names the trial only when it is on (whatever its label is).
        self.assertNotIn(launcher.JUNCTION_PATHS_NAME, launcher.describe_assist_choices({"stops": True}))
        self.assertIn(launcher.JUNCTION_PATHS_NAME, launcher.describe_assist_choices({"junction_paths": True}))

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

    def test_offset_values(self):
        """속도 보정값의 범위와 표현 변환"""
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
        """목적지 입력에 따른 경로와 주행 상태 표시"""
        with tempfile.TemporaryDirectory() as directory:
            route = Path(directory) / "follow-lane.route.json"
            self.assertIsNone(launcher.route_destination(route))
            route.write_text('{"frame_id": "world", "unavailable": "no route", "detail": null}', encoding="utf-8")
            self.assertIs(launcher.route_destination(route), False)
            route.write_text('{"polyline": [[0, 0], [10, 0]], "goal": [10, 0]}', encoding="utf-8")
            self.assertIs(launcher.route_destination(route), True)
            route.write_text("{half", encoding="utf-8")
            self.assertIsNone(launcher.route_destination(route))
        # The status row shows the relay's last release reason only while nothing is armed.
        self.assertIn("manual", launcher.assist_status("autopilot", 0, "manual", False))
        self.assertNotIn("manual", launcher.assist_status("autopilot", 3, "manual", None))

    def test_policy_only_with_the_model_file(self):
        """모델 파일이 있을 때만 학습 정책 선택 허용"""
        base = launcher.planner_command("lane.json", {"stops": False, "overtake_auto": False}, "E")
        with tempfile.TemporaryDirectory() as directory:
            model = Path(directory) / "policy-lane.onnx"
            for policy in ("shadow", "command"):
                choices = {"stops": False, "overtake_auto": False, "policy": policy}
                # No file: the planner starts without the policy.
                self.assertEqual(launcher.planner_command("lane.json", choices, "E", policy_model=model), base)
            model.write_bytes(b"onnx")
            for policy in ("shadow", "command"):
                choices = {"stops": True, "overtake_auto": False, "policy": policy}
                command = launcher.planner_command("lane.json", choices, "E", policy_model=model)
                self.assertEqual(command[-4:], ["-p", "policy:=" + policy, "-p", "policy_model:=" + str(model)])
                self.assertIn("signals:=true", command)
            off = {"stops": False, "overtake_auto": False, "policy": "off"}
            self.assertEqual(launcher.planner_command("lane.json", off, "E", policy_model=model), base)
        # The stored values are off/shadow/command (the labels shown for them may change).
        self.assertEqual(set(launcher.POLICY_NAMES), {"off", "shadow", "command"})
        # The default model path is the repository's apps/learn/models/policy-lane.onnx.
        self.assertEqual(launcher.POLICY_MODEL, ROOT / "apps" / "learn" / "models" / "policy-lane.onnx")


class ChoicesFileTest(unittest.TestCase):
    def test_round_trip_and_bad_files(self):
        """보조 설정을 저장하고 손상된 파일을 읽을 때 기본값 복구"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            self.assertEqual(launcher.load_assist_choices(path), USER)  # no file
            # The user's file as it was (before the zone detour switch): read as it is with the detour off, and
            # written back the same with the detour off.
            mine = {"stops": True, "overtake_auto": True, "policy": "shadow", "junction_paths": True, "yard_auto": True,
                    "engage": "autopilot", "offset_unit": "percent", "offset_value": 9.0, "turn_conflicts": True}
            path.write_text(json.dumps(mine), encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {**mine, "zone_detour": False, "driving": "rules"})
            self.assertEqual(launcher.save_assist_choices(launcher.load_assist_choices(path), path), "")
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), {**mine, "zone_detour": False, "driving": "rules"})
            # A switch turned off stays off, the turn conflicts trial too.
            self.assertEqual(launcher.save_assist_choices(full(stops=True), path), "")
            self.assertEqual(launcher.load_assist_choices(path), full(stops=True))
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), full(stops=True))
            # A switch not given is saved at its default.
            self.assertEqual(launcher.save_assist_choices({"stops": False}, path), "")
            self.assertEqual(launcher.load_assist_choices(path), {**USER, "stops": False})
            path.write_text("{half", encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), USER)
            path.write_text('{"stops": "yes", "overtake_auto": false, "policy": "always", "junction_paths": 1, "engage": "fly"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {**USER, "overtake_auto": False})
            # A file written before the later switches existed: those take their defaults.
            path.write_text('{"stops": false, "overtake_auto": false}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {**USER, "stops": False, "overtake_auto": False})
            # An unknown policy is saved as off.
            launcher.save_assist_choices({"policy": "always"}, path)
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["policy"], "off")
            # The engage mode and the offset (P1-15): kept; out of range clamped; a unit alone takes its default.
            launcher.save_assist_choices(full(engage="cruise", offset_unit="kmh", offset_value=12.5), path)
            self.assertEqual(launcher.load_assist_choices(path), full(engage="cruise", offset_unit="kmh", offset_value=12.5))
            path.write_text('{"offset_unit": "percent", "offset_value": 80}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {**USER, "offset_value": 50.0})
            path.write_text('{"offset_unit": "kmh"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), {**USER, "offset_unit": "kmh", "offset_value": 10.0})
            path.write_text('{"offset_unit": "furlong", "offset_value": "fast"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path), USER)

    def test_zone_detour_only_in_the_file(self):
        """zone_detour has no switch in the window: read from the file, kept when the window saves, and
        drive_speed gets zone_detour:=true only when it is on (nothing when off: the node's default is off)."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            self.assertFalse(launcher.load_assist_choices(path)["zone_detour"])
            path.write_text('{"zone_detour": true, "stops": false}', encoding="utf-8")
            on = launcher.load_assist_choices(path)
            self.assertEqual(on, {**USER, "stops": False, "zone_detour": True})
            self.assertEqual(launcher.save_assist_choices({**on, "offset_value": 12.0}, path), "")
            self.assertIs(json.loads(path.read_text(encoding="utf-8"))["zone_detour"], True)
            path.write_text('{"zone_detour": "yes"}', encoding="utf-8")
            self.assertFalse(launcher.load_assist_choices(path)["zone_detour"])
        base = launcher.drive_speed_command("lane.json", full(), "D", "disengage.jsonl")
        self.assertFalse(any("zone_detour" in a for a in base))
        self.assertEqual(launcher.drive_speed_command("lane.json", full(zone_detour=True), "D", "disengage.jsonl"),
                         base + ["-p", "zone_detour:=true"])
        with_yard = launcher.drive_speed_command("lane.json", full(zone_detour=True), "D", "disengage.jsonl", Path("yards"))
        self.assertIn("zone_detour:=true", with_yard)
        self.assertEqual(with_yard[with_yard.index("zone_detour:=true") - 1], "-p")

    def test_v3_choices(self):
        """V3 설정을 창에서 저장해도 유지하고, 모델이 없으면 두 노드 모두 적용을 끈다."""
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as directory, patch.object(launcher, "NEURAL_PYTHON", Path(sys.executable)):
            path = Path(directory) / "choices.json"
            model = Path(directory) / "Stage 5 best.pt"
            options = dict(driving="neural", neural_policy="v3-hybrid", v3_checkpoint=str(model), v3_value_weight=0.)
            path.write_text(json.dumps(options), encoding="utf-8")
            choices = launcher.load_assist_choices(path)
            self.assertEqual(launcher.save_assist_choices(choices, path), "")
            saved = json.loads(path.read_text(encoding="utf-8"))
            for key, value in options.items():
                self.assertEqual(saved[key], value)
            self.assertNotIn("neural:=drive", launcher.planner_command("lane.json", choices))
            self.assertNotIn("neural_drive:=true", launcher.drive_speed_command("lane.json", choices))
            self.assertIn(str(model), launcher.describe_assist_choices(choices))
            model.touch()
            self.assertIn("neural_drive:=true", launcher.drive_speed_command("lane.json", choices))
            self.assertIn(f"""neural_args:='--v3 "{model}" --v3-hybrid --v3-value-weight 0.0'""",
                          launcher.planner_command("lane.json", choices))
            with patch.object(launcher, "PROJECT_ROOT", Path(directory)):
                raw = full(driving="neural-record", neural_policy="v3-raw", v3_checkpoint=model.name)
                self.assertIn(f"""neural_args:='--v3 "{model}"'""", launcher.planner_command("lane.json", raw))

    def test_who_drives(self):
        """누가 운전할지 고른 값이 저장되고, 신경망을 고르면 두 노드가 그에 맞는 실행 인자를 받는지 확인.
        CUDA 환경 파이썬이 없으면 룰베이스로 달린다."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            python = Path(directory) / "python.exe"
            self.assertEqual(launcher.load_assist_choices(path)["driving"], "rules")
            path.write_text('{"driving": "neural"}', encoding="utf-8")
            on = launcher.load_assist_choices(path)
            self.assertEqual(on, {**USER, "driving": "neural"})
            self.assertEqual(launcher.save_assist_choices({**on, "offset_value": 12.0}, path), "")
            self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["driving"], "neural")
            path.write_text('{"driving": "always"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path)["driving"], "rules")
            saved = launcher.NEURAL_PYTHON
            try:
                launcher.NEURAL_PYTHON = python
                planner_off = launcher.planner_command("lane.json", full(), "E")
                drive_off = launcher.drive_speed_command("lane.json", full(), "D", "disengage.jsonl")
                # No python: off whatever the choice.
                self.assertEqual(launcher.planner_command("lane.json", full(driving="neural"), "E"), planner_off)
                self.assertEqual(launcher.drive_speed_command("lane.json", full(driving="neural"), "D", "disengage.jsonl"), drive_off)
                python.write_bytes(b"")
                for driving, mode in (("neural-record", "shadow"), ("neural", "drive")):
                    command = launcher.planner_command("lane.json", full(driving=driving), "E", neural_log_dir=Path(directory))
                    self.assertEqual(command, planner_off + ["-p", "neural:=" + mode, "-p", "neural_python:=" + str(python),
                                                             "-p", "neural_script:=" + str(launcher.NEURAL_SCRIPT),
                                                             "-p", "neural_log_dir:=" + str(Path(directory)), "-p", "engage:=autopilot",
                                                             "-p", "speed_offset_percent:=10.0", "-p", "speed_offset_kmh:=0.0"])
                # The network's reference speed has drive_speed's rule: the cruise rule without the autopilot's offset.
                cruise = launcher.planner_command("lane.json", full(driving="neural-record", engage="cruise"), "E", neural_log_dir=Path(directory))
                self.assertEqual(cruise[-2:], ["-p", "engage:=cruise"])
                self.assertEqual(launcher.drive_speed_command("lane.json", full(driving="neural-record"), "D", "disengage.jsonl"), drive_off)
                self.assertEqual(launcher.drive_speed_command("lane.json", full(driving="neural"), "D", "disengage.jsonl"),
                                 drive_off + ["-p", "neural_drive:=true"])
                self.assertEqual(launcher.planner_command("lane.json", full(driving="sometimes"), "E"), planner_off)
            finally:
                launcher.NEURAL_PYTHON = saved
        self.assertEqual(launcher.NEURAL_SCRIPT, ROOT / "apps" / "sim" / "python" / "traj_policy.py")
        self.assertEqual(launcher.NEURAL_PYTHON, ROOT / "apps" / "learn" / ".venv-cuda" / "Scripts" / "python.exe")

    def test_file_of_the_older_names(self):
        """예전 이름으로 저장된 설정 파일을 같은 뜻으로 읽고, 저장하면 새 이름만 남는지 확인"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            for mode, driving in (("off", "rules"), ("shadow", "neural-record"), ("drive", "neural")):
                path.write_text(json.dumps({"mppi": mode, "mppi_policy": "v3-hybrid", "v3_checkpoint": "a.pt"}), encoding="utf-8")
                choices = launcher.load_assist_choices(path)
                self.assertEqual(choices, {**USER, "driving": driving, "neural_policy": "v3-hybrid", "v3_checkpoint": "a.pt"})
                self.assertEqual(launcher.save_assist_choices(choices, path), "")
                self.assertEqual(json.loads(path.read_text(encoding="utf-8")), choices)
            path.write_text('{"mppi": "drive", "driving": "rules"}', encoding="utf-8")
            self.assertEqual(launcher.load_assist_choices(path)["driving"], "rules")

    def test_not_in_the_relay_settings(self):
        """운전 보조 설정을 런처 전용 파일에 저장한다."""
        self.assertEqual(launcher.CHOICES.name, "launcher.local.json")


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
    c.drive_restart, c.planner_restart, c.last_route = False, False, 0.0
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
        """보조 기능이 꺼진 상태에서는 계획기 설정만 저장"""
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

    def test_while_running_only_the_planner_restarts_with_the_policy(self):
        """정책 변경 시 실행 중인 계획기만 재시작"""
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

    def test_the_stop_switch_while_running_sets_drive_speeds_preview(self):
        """정지 규칙 변경을 속도 제어기의 전방 판단에 반영"""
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
        self.assertIn("scene_junction_speed_cap:=true", spawned[0][0])
        self.assertEqual(spawned[5][0], launcher.limit_preview_command(False))
        self.assertEqual(spawned[6][0], launcher.drive_speed_parameter_command("junction_speed_cap", False))
        self.assertEqual(c.param_wanted, {})   # every set ended as done

    def test_the_wide_turns_switch_while_running_sets_drive_speed_only(self):
        """큰 회전 반경 설정을 속도 제어기에만 전달"""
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
        """보조 기능이 꺼진 상태에서는 속도 제어 설정만 저장"""
        spawned = []
        c = controller(spawned, running=False)
        c.assist_choices = full()
        c._apply_drive_choices("cruise", "percent", 10)
        self.assertEqual(launcher.load_assist_choices(), full(engage="cruise"))
        c._apply_drive_choices("autopilot", "kmh", 99)
        self.assertEqual(launcher.load_assist_choices(), full(offset_unit="kmh", offset_value=30.0))
        self.assertEqual(spawned, [])

    def test_a_new_offset_is_set_on_drive_speed(self):
        """속도 보정값을 재시작 없이 갱신"""
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c.assist_choices = full()
        c._apply_drive_choices("autopilot", "kmh", 5)
        self.assertEqual([command for command, _ in spawned],
                         [launcher.param_set_command("/ets2_drive_speed", "speed_offset_percent", "0.0"),
                          launcher.param_set_command("/ets2_drive_speed", "speed_offset_kmh", "5.0")])
        finish_parameter_sets(c, ["Set parameter successful"])
        self.assertEqual(c.param_wanted, {})
        # The same values again (the spin box left without a change): nothing sent.
        spawned.clear()
        c._apply_drive_choices("autopilot", "kmh", 5.0)
        self.assertEqual(spawned, [])
        # Cruise mode does not use it: remembered, not sent.
        c.assist_choices = full(engage="cruise")
        c._apply_drive_choices("cruise", "percent", 20)
        self.assertEqual(spawned, [])

    def test_a_new_mode_restarts_drive_speed_once_released(self):
        """제어 모드 변경은 운전 보조 해제 후 재시작"""
        spawned = []
        old = FakeProcess()
        c = controller(spawned, drive=old)
        c.assist_choices = full()
        self.relay(c, 3)                      # armed: wait for the release
        c._apply_drive_choices("cruise", "percent", 10)
        self.assertEqual([source for _, source in spawned], ["planner"])
        self.assertNotIn("destination_stop:=true", spawned[0][0])
        self.assertTrue(c.drive_restart)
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
        # No fresh relay report: counted as armed (wait).
        c.last_relay = time.monotonic() - 10
        c._apply_drive_choices("cruise", "percent", 10)
        self.assertTrue(c.drive_restart)


    def test_who_drives_changes_once_released(self):
        """운전 중에 누가 운전할지 바꾸면 두 노드를 함께, 해제된 뒤에 다시 띄우는지 확인"""
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c.assist_choices = full()
        with tempfile.TemporaryDirectory() as directory:
            python = Path(directory) / "python.exe"
            python.write_bytes(b"")
            saved, launcher.NEURAL_PYTHON = launcher.NEURAL_PYTHON, python
            try:
                self.relay(c, 3)                      # armed
                c._apply_driving("neural")
                self.assertEqual(launcher.load_assist_choices()["driving"], "neural")
                c._restart_drive_if_released()
                self.assertEqual(spawned, [])
                self.relay(c, 0)                      # released
                c._restart_drive_if_released()
                self.assertEqual([source for _, source in spawned], ["planner", "drive"])
                self.assertIn("neural:=drive", spawned[0][0])
                self.assertIn("neural_drive:=true", spawned[1][0])
                spawned.clear()
                c._apply_driving("neural")            # the same choice: nothing
                self.assertEqual(spawned, [])
                c._apply_driving("rules")             # nothing armed: at once
                self.assertEqual([source for _, source in spawned], ["planner", "drive"])
                self.assertFalse(any("neural" in word for command, _ in spawned for word in command))
            finally:
                launcher.NEURAL_PYTHON = saved


# A `ros2 param set` that fails (P1-8: "Node not found" right after each start of the 2026-12-01 drives)
# is sent again, and the log says each outcome.
class ParameterSetTest(unittest.TestCase):
    def test_outcome_of_the_command_output(self):
        """매개변수 명령 응답에서 적용 성공과 실패 구분"""
        self.assertEqual(launcher.param_set_result(["x [RTPS_TRANSPORT_SHM Error] Failed init_port", "Set parameter successful"]), "ok")
        self.assertEqual(launcher.param_set_result(["Set parameter successful: because"]), "ok")
        self.assertEqual(launcher.param_set_result(["x [RTPS_TRANSPORT_SHM Error] Failed init_port", "Node not found"]), "Node not found")
        self.assertEqual(launcher.param_set_result(["Setting parameter failed: read only"]), "Setting parameter failed: read only")
        self.assertEqual(launcher.param_set_result(["Traceback (most recent call last):", "RuntimeError: Wait for service timed out"]),
                         "RuntimeError: Wait for service timed out")
        # Fast DDS's shared memory notices alone are no answer, the same as no output at all.
        silent = launcher.param_set_result([])
        self.assertNotEqual(silent, "ok")
        self.assertEqual(launcher.param_set_result(["2026 [RTPS_TRANSPORT_SHM Error] Failed init_port"]), silent)

    def test_a_failed_set_is_sent_again_until_it_takes(self):
        """매개변수 설정 실패 시 재시도"""
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "junction_speed_cap", True)
        self.assertEqual(spawned, [(launcher.drive_speed_parameter_command("junction_speed_cap", True), "param")])
        finish_parameter_sets(c, ["Node not found"], now=100.0)
        c._send_parameters(101.9)
        self.assertEqual(len(spawned), 1)                                      # not yet
        c._send_parameters(102.0)
        self.assertEqual(len(spawned), 2)
        self.assertEqual(spawned[1][0], spawned[0][0])
        finish_parameter_sets(c, ["Set parameter successful"], now=103.0)
        self.assertEqual(c.param_wanted, {})
        c._send_parameters(200.0)
        self.assertEqual(len(spawned), 2)

    def test_three_tries_then_it_gives_up(self):
        """세 번 실패하면 매개변수 적용 중단"""
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "limit_preview", False)
        for k in range(3):
            finish_parameter_sets(c, ["Node not found"], now=10.0 * k)
            c._send_parameters(10.0 * k + 2)
        self.assertEqual(len(spawned), 3)
        self.assertEqual(c.param_wanted, {})

    def test_a_newer_value_waits_for_the_set_in_flight(self):
        """실행 중인 설정 요청이 끝난 뒤 최신 값 적용"""
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "junction_paths", True)
        c._want_parameter("/ets2_drive_speed", "junction_paths", False)        # the switch pressed again at once
        self.assertEqual(len(spawned), 1)                                      # never two sets of one parameter at once
        finish_parameter_sets(c, ["Set parameter successful"], now=5.0)
        self.assertEqual(spawned[1][0], launcher.drive_speed_parameter_command("junction_paths", False))
        finish_parameter_sets(c, ["Set parameter successful"], now=6.0)
        self.assertEqual(len(spawned), 2)
        self.assertEqual(c.param_wanted, {})

    def test_dropped_when_drive_speed_is_gone(self):
        """제어기 종료 시 대기 중인 설정 요청 취소"""
        spawned = []
        c = controller(spawned, drive=FakeProcess())
        c._want_parameter("/ets2_drive_speed", "limit_preview", True)
        finish_parameter_sets(c, ["Node not found"], now=0.0)
        c.drive = FakeProcess(running=False)
        c._send_parameters(5.0)
        self.assertEqual(len(spawned), 1)
        self.assertEqual(c.param_wanted, {})

    def test_the_output_lines_reach_the_set_through_observe(self):
        """관측된 명령 응답에 따라 요청 상태 정리"""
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
        # "Set parameter successful" reached the set: it ended as done (no output would have kept it for a retry).
        self.assertEqual(c.param_wanted, {})
        self.assertEqual(c.param_pids, {})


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
        """릴레이 초기화 도중 센서 설정 명령 보류"""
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
        """야드 모드에 맞는 명령과 라이브러리 선택"""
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
            (root / "1.62.3.3" / "index.json").write_text('{"version": 1}', encoding="utf-8")
            self.assertFalse(launcher.yard_library_ready(root, "1.62.3.3"))
            (root / "1.62.3.3" / "index.json").write_text('{"version": 2}', encoding="utf-8")
            self.assertFalse(launcher.yard_library_ready(root, "1.62.3.3"))
            (root / "1.62.3.3" / "index.json").write_text('{"version": 3}', encoding="utf-8")
            self.assertTrue(launcher.yard_library_ready(root, "1.62.3.3"))
            self.assertFalse(launcher.yard_library_ready(root, ""))
            self.assertEqual(launcher.game_file_version(root), "")   # no exe there
        # The log's phrase only when the switch is off.
        self.assertNotIn(launcher.YARD_AUTO_NAME, launcher.describe_assist_choices({}))
        self.assertIn(launcher.YARD_AUTO_NAME, launcher.describe_assist_choices({"yard_auto": False}))

    def test_remembered(self):
        """다시 시작할 때 야드 설정 복원"""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "launcher.local.json"
            self.assertTrue(launcher.load_assist_choices(path)["yard_auto"])
            launcher.save_assist_choices(full(yard_auto=False), path)
            self.assertFalse(launcher.load_assist_choices(path)["yard_auto"])
            path.write_text('{"yard_auto": "no"}', encoding="utf-8")
            self.assertTrue(launcher.load_assist_choices(path)["yard_auto"])

    def test_the_switch_while_running_sets_drive_speed_only(self):
        """야드 모드 전환 시 속도 제어기에만 설정 전달"""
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
