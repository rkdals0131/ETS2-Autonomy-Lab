"""Windows control window for one owned relay, Foxglove server, the driving assistance (autopilot or
cruise button) and recorder.

Run inside the pixi environment (`pixi run launcher`): every child inherits the
activated ROS 2 environment, with ROS 2 over UDP instead of shared memory (ros_transport.py).
"""
from collections import deque
import ctypes as C
from ctypes import wintypes as W
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import shutil
import socket
import subprocess
import sys
import threading
import time
import uuid

APP_ROOT = Path(__file__).resolve().parent
PROJECT_ROOT = APP_ROOT.parents[1]
BRIDGE_ROOT = PROJECT_ROOT / "bridge"
RELAY = PROJECT_ROOT / "ros2" / "install" / "lib" / "ets2_relay" / "ets2_relay.exe"
LOG_ROOT = BRIDGE_ROOT / "recordings" / "logs"
# The launcher's own remembered choices (the assistance switches), next to bridge.local.json but
# apart from it: the relay reads that file and rejects keys it does not know. Git-ignored (*.local.json).
CHOICES = BRIDGE_ROOT / "config" / "launcher.local.json"
# The learned tactical policy's model (docs/38) for the planner's policy switch: off, shadow
# (shown as "기록만(섀도 모드)": it decides beside the behavior tree and is recorded and compared,
# the tree decides) or command (shown as "차선 변경에 적용": its lane changes replace overtaking
# and keep right). Without the file the switch is disabled. The stored values stay off/shadow/command.
POLICY_MODEL = PROJECT_ROOT / "apps" / "learn" / "models" / "policy-lane.onnx"
POLICY_NAMES = {"off": "끔", "shadow": "기록만(섀도 모드)", "command": "차선 변경에 적용"}
# Who decides the driving, chosen in the window ("driving"), and the planner's neural parameter for each.
DRIVING_NAMES = {"rules": "룰베이스", "neural-record": "신경망(기록만)", "neural": "신경망"}
NEURAL_MODES = {"rules": "off", "neural-record": "shadow", "neural": "drive"}
NEURAL_POLICIES = {"mppi": "Python MPPI", "v3-hybrid": "cruise.py 규칙을 함께 씀", "v3-raw": "cruise.py 규칙 점수만 함께 씀"}
NEURAL_OPTIONS = ("neural_policy", "v3_checkpoint", "v3_value_weight")
NEURAL_PYTHON = PROJECT_ROOT / "apps" / "learn" / ".venv-cuda" / "Scripts" / "python.exe"
NEURAL_SCRIPT = PROJECT_ROOT / "apps" / "sim" / "python" / "traj_policy.py"
NEURAL_LOG_DIR = LOG_ROOT / "neural"
NEURAL_CLOSE_S = 18   # the planner's end while its child closes stdin and finishes its gzip trailer
# The stop switch's label (the checkbox and the log): the planner's stops (traffic lights, barriers,
# stop signs, the destination), the turn signals at
# junctions, paying at a manual toll booth (the game's Enter, pressed only there), and drive_speed's
# speed limit preview (the lane file's lower limits ahead are reached by their sign) and junction
# speed cap (slower through junction turns; shown in the policy scene).
STOPS_NAME = "교통 규칙(신호·정지·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속)"
# A separate trial switch: drive_speed's wide junction turns (junction_paths), a path swung out into the
# junction's free space so the trailer stays off the inner corner.
JUNCTION_PATHS_NAME = "교차로에서 크게 돌기(시험)"
# A second trial switch: drive_speed's turn conflicts (turn_conflicts): in a junction turn that needs space
# outside its lane the truck waits at a wait line, slows or creeps by what the other vehicles will do.
TURN_CONFLICTS_NAME = "교차로 양보와 회전 중 대기(시험)"
# drive_speed's yard mode (S43, autopilot only; on by default): off a lane in a company yard the pad's LB+RT
# couples the job's trailer and leaves the yard onto a lane (then the autopilot drives on), and at the
# destination, after the player chose the spot (Enter on the company's marker), it backs the trailer into
# the spot and drops it. drive_speed's yard parameter (set on the running node); the yard library (C8, the
# provider's --export-yard-library) is YARD_LIBRARY/<the game's exe version>/, exported in the background at
# the assistance's start when its index.json is missing.
YARD_AUTO_NAME = "야드 자동(연결·나가기·주차)"
YARD_LIBRARY = BRIDGE_ROOT / "recordings" / "yards"
# How the assistance engages (drive_speed's engage, P1-15): "autopilot", the default since 2026-12-01 (the
# pad's LB+RT, read by drive_speed through XInput, engages also at a standstill: engine, parking brake off,
# drive; the truck drives to the game's GPS destination at the road's limit plus the offset and parks
# there; without a destination it follows the lane), or "cruise" (the game's cruise control button at its
# speed, as before). A change restarts drive_speed while nothing is armed.
ENGAGE_NAMES = {"autopilot": "목적지 자율주행(정지에서도 켬)", "cruise": "크루즈 속도로 ACC·LCC(기존)"}
DEFAULT_ENGAGE = "autopilot"
# The autopilot's target over the road's limit: percent (the default, +10 %: the user's choice, 2026-12-01)
# or km/h, with drive_speed's ranges (parameters.hpp). drive_speed takes both (speed_offset_percent,
# speed_offset_kmh, doubles), the one not chosen 0; a change is set on the running node.
OFFSET_UNITS = {"percent": ("%", 50.0), "kmh": ("km/h", 30.0)}
DEFAULT_OFFSET = {"percent": 10.0, "kmh": 10.0}
# The choices file's values without a file or a valid value. The window shows only the offset; the rest
# are set in the file (zone_detour: drive_speed's detour round obstacles in low-speed zones, only in the file).
DEFAULT_CHOICES = {"stops": True, "overtake_auto": True, "policy": "off", "junction_paths": True,
                   "turn_conflicts": True, "yard_auto": True, "zone_detour": False, "engage": DEFAULT_ENGAGE,
                   "offset_unit": "percent", "offset_value": DEFAULT_OFFSET["percent"], "driving": "rules"}
CHOICE_SWITCHES = ("stops", "overtake_auto", "junction_paths", "turn_conflicts", "yard_auto", "zone_detour")
# The relay's cadences, written into RELAY_CONFIG unless bridge.local.json sets them: the LiDAR range image
# on range/compressed (lidar_range_hz while the truck moves, lidar_range_still_hz while it stands) and the
# camera preview JPEGs (preview_hz while it moves, preview_still_hz while it stands).
LIDAR_RANGE_HZ = 5.0
LIDAR_RANGE_STILL_HZ = 0.5
PREVIEW_HZ = 2.0
PREVIEW_STILL_HZ = 0.2
RELAY_CONFIG = "relay.local.json"
FOXGLOVE_PORT = 8765
sys.path.insert(0, str(PROJECT_ROOT / "ot" / "py"))
from otpy.client import Client, LoaderClient
import bag_recording
from bag_recording import BagRecording
import cpu_layout
from ros_transport import ros_environment

K = C.WinDLL("kernel32", use_last_error=True)
for name, result, args in [
    ("CreateMutexW", W.HANDLE, [C.c_void_p, W.BOOL, W.LPCWSTR]),
    ("CreateEventW", W.HANDLE, [C.c_void_p, W.BOOL, W.BOOL, W.LPCWSTR]),
    ("CreateJobObjectW", W.HANDLE, [C.c_void_p, W.LPCWSTR]),
    ("SetInformationJobObject", W.BOOL, [W.HANDLE, C.c_int, C.c_void_p, W.DWORD]),
    ("AssignProcessToJobObject", W.BOOL, [W.HANDLE, W.HANDLE]),
    ("WaitForSingleObject", W.DWORD, [W.HANDLE, W.DWORD]),
    ("SetEvent", W.BOOL, [W.HANDLE]),
    ("CloseHandle", W.BOOL, [W.HANDLE]),
    ("OpenProcess", W.HANDLE, [W.DWORD, W.BOOL, W.DWORD]),
    ("TerminateProcess", W.BOOL, [W.HANDLE, W.UINT]),
]:
    fn = getattr(K, name)
    fn.restype, fn.argtypes = result, args
NT = C.WinDLL("ntdll")
NT.NtResumeProcess.restype, NT.NtResumeProcess.argtypes = C.c_long, [W.HANDLE]
CREATE_SUSPENDED = 0x4


class Job:
    def __init__(self, affinity=0):
        class Basic(C.Structure):
            _fields_ = [("process_time", C.c_int64), ("job_time", C.c_int64),
                        ("flags", W.DWORD), ("min_working", C.c_size_t),
                        ("max_working", C.c_size_t), ("active", W.DWORD),
                        ("affinity", C.c_size_t), ("priority", W.DWORD), ("scheduling", W.DWORD)]
        class Limits(C.Structure):
            _fields_ = [("basic", Basic), ("io", C.c_uint64 * 6),
                        ("process_memory", C.c_size_t), ("job_memory", C.c_size_t),
                        ("peak_process", C.c_size_t), ("peak_job", C.c_size_t)]
        self.handle = K.CreateJobObjectW(None, None)
        limits = Limits()
        limits.basic.flags = 0x2000  # KILL_ON_JOB_CLOSE
        if affinity:  # Children stay off the game's cores (cpu_layout).
            limits.basic.flags |= 0x10
            limits.basic.affinity = affinity
        if not self.handle or not K.SetInformationJobObject(self.handle, 9, C.byref(limits), C.sizeof(limits)):
            self.close()
            raise C.WinError(C.get_last_error())

    def add(self, process):
        if not K.AssignProcessToJobObject(self.handle, W.HANDLE(int(process._handle))):
            process.kill()
            process.wait()
            raise C.WinError(C.get_last_error())

    def popen(self, command, **options):
        """subprocess.Popen with the child in this job before it runs any code: created suspended,
        assigned, then resumed. Assigned after Popen returns, a child that starts its own child at
        once (`ros2` is ros2.exe -> python -> the node) could leave that one outside the job, so
        outside KILL_ON_JOB_CLOSE and the helper-core affinity. Without env, ros_environment()."""
        options["creationflags"] = options.get("creationflags", 0) | CREATE_SUSPENDED
        options.setdefault("env", ros_environment())
        process = subprocess.Popen(command, **options)
        self.add(process)
        status = NT.NtResumeProcess(W.HANDLE(int(process._handle)))
        if status != 0:
            process.kill()
            process.wait()
            raise OSError(f"NtResumeProcess failed: NTSTATUS 0x{status & 0xFFFFFFFF:08X}")
        return process

    def close(self):
        if self.handle:
            K.CloseHandle(self.handle)
            self.handle = None


def terminate(pid):
    handle = K.OpenProcess(0x0001, False, pid)  # PROCESS_TERMINATE
    if handle:
        K.TerminateProcess(handle, 1)
        K.CloseHandle(handle)


class StopEvent:
    """Named manual-reset event a child waits on (relay, --stop-event of ROS nodes)."""
    def __init__(self, role):
        self.name = f"Local\\ETS2AutonomyLab.Stop.{role}.{uuid.uuid4().hex}"
        self.handle = K.CreateEventW(None, True, False, self.name)
        if not self.handle:
            raise C.WinError(C.get_last_error())

    def set(self):
        if self.handle:
            K.SetEvent(self.handle)

    def close(self):
        if self.handle:
            K.CloseHandle(self.handle)
            self.handle = None


def fastdds_shm_directory():
    return Path(os.environ.get("PROGRAMDATA") or r"C:\ProgramData") / "eprosima" / "fastrtps_interprocess"


def remove_stale_shm(directory):
    """Delete fastrtps_* files a killed ROS process left behind; returns (files, bytes).
    Files a live process holds open are locked by Windows and are skipped. Never raises."""
    removed = size = 0
    try:
        entries = list(os.scandir(directory))
    except OSError:
        return 0, 0
    for entry in entries:
        try:
            if not entry.name.startswith("fastrtps_") or not entry.is_file(follow_symlinks=False):
                continue
            length = entry.stat(follow_symlinks=False).st_size
            os.remove(entry.path)
        except OSError:
            continue
        removed += 1
        size += length
    return removed, size


def clean_offset(unit, value):
    """The autopilot's offset as drive_speed takes it: a known unit (else percent) and a finite number in
    its range (clamped; not a number: that unit's default), to 0.1."""
    unit = unit if unit in OFFSET_UNITS else "percent"
    try:
        number = float(value)
    except (TypeError, ValueError):
        number = math.nan
    if isinstance(value, bool) or not math.isfinite(number):
        number = DEFAULT_OFFSET[unit]
    return unit, round(min(max(number, 0.0), OFFSET_UNITS[unit][1]), 1)


def engage_of(choices):
    """The engage mode of the choices: autopilot unless cruise is chosen."""
    return choices.get("engage") if choices.get("engage") in ENGAGE_NAMES else DEFAULT_ENGAGE


def offset_parameters(choices):
    """drive_speed's speed_offset_percent and speed_offset_kmh for the choices (the one not chosen 0), as
    `ros2 param` values (doubles: "10.0", an integer would be refused)."""
    unit, value = clean_offset(choices.get("offset_unit"), choices.get("offset_value", DEFAULT_OFFSET.get(choices.get("offset_unit"), 10.0)))
    return [("speed_offset_percent", f"{value if unit == 'percent' else 0.0:.1f}"),
            ("speed_offset_kmh", f"{value if unit == 'kmh' else 0.0:.1f}")]


def describe_drive_choices(choices):
    """One Korean phrase for the log: the engage mode and, for the autopilot, its target."""
    engage = engage_of(choices)
    if engage != "autopilot":
        return ENGAGE_NAMES[engage]
    unit, value = clean_offset(choices.get("offset_unit"), choices.get("offset_value", 10.0))
    return f"{ENGAGE_NAMES[engage]}, 목표 제한속도 +{value:g}{OFFSET_UNITS[unit][0]}"


def route_destination(route_path):
    """Whether the game has a GPS destination, from the provider's route file (<follow output stem>.route.json):
    True with a polyline of at least two points, False for "unavailable" (no destination), None without a
    readable file (drive_speed's autopilot.hpp reads it the same way)."""
    try:
        data = json.loads(Path(route_path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    if "unavailable" in data:
        return False
    polyline = data.get("polyline")
    return isinstance(polyline, list) and len(polyline) >= 2


def current_choices(data):
    """A choices file's values under the names in use: the older "mppi" and "mppi_policy" as "driving" and
    "neural_policy" when those are absent."""
    data = dict(data)
    mode, policy = data.pop("mppi", None), data.pop("mppi_policy", None)
    for name, value in NEURAL_MODES.items():
        if mode == value:
            data.setdefault("driving", name)
    if policy is not None:
        data.setdefault("neural_policy", policy)
    return data


def load_assist_choices(path=None):
    """The assistance switches as last chosen: stops (traffic lights, barriers, stop signs, destination, with turn signals at junctions, the toll booth's payment, the speed limit
    preview and the junction speed cap), automatic overtaking and keep right, the learned policy (off,
    shadow, command), the wide junction turns and turn conflicts trials, the yard mode, the engage mode
    (autopilot, cruise), the autopilot's offset (unit and value), who decides the driving and the zone
    detour (file only).
    DEFAULT_CHOICES without a readable
    file; a value of the wrong kind is the default."""
    choices = dict(DEFAULT_CHOICES)
    try:
        data = json.loads(Path(path or CHOICES).read_text(encoding="utf-8"))
        if isinstance(data, dict):
            data = current_choices(data)
            for name in CHOICE_SWITCHES:
                if isinstance(data.get(name), bool):
                    choices[name] = data[name]
            if data.get("policy") in POLICY_NAMES:
                choices["policy"] = data["policy"]
            if data.get("engage") in ENGAGE_NAMES:
                choices["engage"] = data["engage"]
            choices["driving"] = driving_of(data)
            choices.update({k: data[k] for k in NEURAL_OPTIONS if k in data})
            if data.get("offset_unit") in OFFSET_UNITS:
                choices["offset_unit"] = data["offset_unit"]
                choices["offset_value"] = DEFAULT_OFFSET[data["offset_unit"]]
            if "offset_value" in data:
                choices["offset_unit"], choices["offset_value"] = clean_offset(choices["offset_unit"], data["offset_value"])
    except (OSError, ValueError):
        pass
    return choices


def save_assist_choices(choices, path=None):
    """Write the switches (whole file, replaced at once). Returns the error text, "" when saved."""
    try:
        path = Path(path or CHOICES)
        temporary = path.with_name(path.name + ".tmp")
        policy = choices.get("policy", DEFAULT_CHOICES["policy"])
        unit, value = clean_offset(choices.get("offset_unit"), choices.get("offset_value", DEFAULT_OFFSET.get(choices.get("offset_unit"), 10.0)))
        data = {name: bool(choices.get(name, DEFAULT_CHOICES[name])) for name in CHOICE_SWITCHES}
        data.update(policy=policy if policy in POLICY_NAMES else "off", engage=engage_of(choices), offset_unit=unit, offset_value=value,
                    driving=driving_of(choices))
        data.update({k: choices[k] for k in NEURAL_OPTIONS if k in choices})
        temporary.write_text(json.dumps(data), encoding="utf-8")
        os.replace(temporary, path)
        return ""
    except OSError as error:
        return str(error)


def relay_settings(settings):
    """The relay's settings: bridge.local.json's, with the LiDAR range and preview cadences where that file
    has none."""
    return {"lidar_range_hz": LIDAR_RANGE_HZ, "lidar_range_still_hz": LIDAR_RANGE_STILL_HZ,
            "preview_hz": PREVIEW_HZ, "preview_still_hz": PREVIEW_STILL_HZ, **settings}


def write_relay_config(config):
    """RELAY_CONFIG beside config (the relay resolves the rig and LiDAR files from its config's folder), with
    relay_settings of config; the path the relay is started with. config itself when it cannot be read or
    the file not written (the relay then says what is wrong with it)."""
    config = Path(config)
    try:
        settings = json.loads(config.read_text(encoding="utf-8"))
        if not isinstance(settings, dict):
            return config
        path = config.with_name(RELAY_CONFIG)
        temporary = path.with_name(path.name + ".tmp")
        temporary.write_text(json.dumps(relay_settings(settings), indent=2) + "\n", encoding="utf-8")
        os.replace(temporary, path)
        return path
    except (OSError, ValueError):
        return config


def driving_of(choices):
    """Who decides the driving: the rules unless the network is chosen."""
    return choices.get("driving") if choices.get("driving") in DRIVING_NAMES else DEFAULT_CHOICES["driving"]


def neural_error(choices, python=None):
    policy = choices.get("neural_policy", "mppi")
    if not isinstance(policy, str) or policy not in NEURAL_POLICIES:
        return f"알 수 없는 neural_policy {policy}"
    if policy != "mppi":
        path = choices.get("v3_checkpoint")
        if not isinstance(path, str) or not path or not (PROJECT_ROOT / path).is_file():
            return f"모델 파일 없음 ({path})"
        weight = choices.get("v3_value_weight")
        if weight is not None and (type(weight) not in (int, float) or not math.isfinite(weight)):
            return "v3_value_weight에 유한한 숫자가 필요함"
    if not Path(python or NEURAL_PYTHON).is_file():
        return "CUDA 환경 파이썬 없음"
    return ""


def neural_mode(choices, python=None):
    """The planner's neural parameter in force: off with the rules, and when the network cannot start."""
    mode = NEURAL_MODES[driving_of(choices)]
    return "off" if mode == "off" or neural_error(choices, python) else mode


def driving_note(choices):
    """What the choice of who drives does now, for the window and the log ("" with the rules)."""
    driving = driving_of(choices)
    if driving == "rules":
        return ""
    if error := neural_error(choices):
        return f"신경망을 켤 수 없어 룰베이스가 운전합니다: {error}"
    policy = choices.get("neural_policy", "mppi")
    what = NEURAL_POLICIES[policy] + (f" · 모델 {choices['v3_checkpoint']}" if policy != "mppi" else " · 설정에 모델이 없음")
    return ("운전은 룰베이스가 하고 신경망의 답만 기록합니다 · " if driving == "neural-record" else "") + what


def planner_command(path_file, choices, stop_event=None, policy_model=None, neural_log_dir=None):
    """The planner's command line: the lane file, commanding the turn signal, and the switches
    (stops: signals, barriers, destination stops, stop signs, the turn signals
    at junctions and the manual toll booth's payment on, and the scene with drive_speed's
    junction speed cap, which the same switch turns on there; without it the autopilot still gets the
    destination stop, where it parks and hands over: when the choices say engage autopilot, as the
    launcher's always do (load_assist_choices), not for a caller that gives the switches alone such as
    apps/replay; the LiDAR obstacle stop on its default, acting only in low-speed zones with the yard library's
    company yards among them; overtake_auto:
    overtake_policy auto, which also changes back to the right lane by itself;
    policy shadow or command with the model file, only when that file exists; with the network chosen its
    child, its answers logged in neural_log_dir, NEURAL_LOG_DIR by default, with drive_speed's speed rule for
    its reference speed: the engage mode and, for the autopilot, the offset as drive_speed gets them)."""
    command = ["ros2", "run", "ets2_autonomy", "planner"]
    if stop_event:
        command += ["--stop-event", stop_event]
    command += ["--ros-args", "-p", "path_file:=" + str(path_file), "-p", "command:=true", "-p", "yard_library:=" + str(YARD_LIBRARY)]
    if choices.get("stops"):
        command += ["-p", "signals:=true", "-p", "barriers:=true", "-p", "destination_stop:=true",
                    "-p", "turn_blinkers:=true", "-p", "toll_activate:=true",
                    "-p", "stop_signs:=true", "-p", "scene_junction_speed_cap:=true"]
    elif choices.get("engage") == "autopilot":
        command += ["-p", "destination_stop:=true"]
    if choices.get("overtake_auto"):
        command += ["-p", "overtake_policy:=auto"]
    model = Path(policy_model or POLICY_MODEL)
    if choices.get("policy") in ("shadow", "command") and model.is_file():
        command += ["-p", "policy:=" + choices["policy"], "-p", "policy_model:=" + str(model)]
    neural = neural_mode(choices)
    if neural != "off":
        command += ["-p", "neural:=" + neural, "-p", "neural_python:=" + str(NEURAL_PYTHON), "-p", "neural_script:=" + str(NEURAL_SCRIPT),
                    "-p", "neural_log_dir:=" + str(neural_log_dir or NEURAL_LOG_DIR), "-p", "engage:=" + engage_of(choices)]
        if choices.get("neural_policy", "mppi") != "mppi":
            args = ["--v3", str(PROJECT_ROOT / choices["v3_checkpoint"])]
            if choices["neural_policy"] == "v3-hybrid":
                args.append("--v3-hybrid")
            if choices.get("v3_value_weight") is not None:
                args.extend(["--v3-value-weight", str(choices["v3_value_weight"])])
            # Windows child command line inside a ROS YAML string scalar.
            value = subprocess.list2cmdline(args).replace("'", "''")
            command += ["-p", f"neural_args:='{value}'"]
        if engage_of(choices) == "autopilot":
            for name, value in offset_parameters(choices):
                command += ["-p", f"{name}:={value}"]
    return command


def drive_speed_command(path_file, choices, stop_event=None, event_log=None, yard_library=None, yard_game_version=""):
    """drive_speed's command line for the resident assistance: armed, waiting for its engage input (the
    autopilot: the pad's LB+RT or the game's cruise control button; cruise: the game's cruise control
    button), both axes, the provider's follow file, the disengage log, the autopilot's offset; with the stop
    switch the speed limit preview (limit_preview: a lower limit ahead in the lane file is reached by its
    sign; drive_speed owns it, the planner only shows it) and the junction speed cap (junction_speed_cap:
    slower through junction turns); with the trial switches the wide junction turns (junction_paths) and
    the turn conflicts (turn_conflicts); with the zone_detour switch (launcher.local.json only) the detour
    round obstacles in low-speed zones (zone_detour); with the network driving its controls
    (neural_drive). The
    autopilot with a yard library root: the yard mode (yard: the yard switch, on unless chosen off;
    yard_library; yard_game_version, the game's exe version, when known: drive_speed reads that folder,
    else the newest with a warning)."""
    engage = engage_of(choices)
    command = ["ros2", "run", "ets2_autonomy", "drive_speed"]
    if stop_event:
        command += ["--stop-event", stop_event]
    command += ["--ros-args", "-p", "arm:=true", "-p", "engage:=" + engage, "-p", "path_file:=" + str(path_file),
                "-p", "acc_enabled:=true", "-p", "lcc_enabled:=true"]
    if event_log:
        # Why each engagement ended, with the last 10 s, without a recording.
        command += ["-p", "event_log:=" + str(event_log)]
    if engage == "autopilot":
        for name, value in offset_parameters(choices):
            command += ["-p", f"{name}:={value}"]
    if choices.get("stops"):
        command += ["-p", "limit_preview:=true", "-p", "junction_speed_cap:=true"]
    if choices.get("junction_paths"):
        command += ["-p", "junction_paths:=true"]
    if choices.get("turn_conflicts"):
        command += ["-p", "turn_conflicts:=true"]
    if choices.get("zone_detour"):
        command += ["-p", "zone_detour:=true"]
    if neural_mode(choices) == "drive":
        command += ["-p", "neural_drive:=true"]
    if engage == "autopilot" and yard_library:
        command += ["-p", "yard:=" + ("true" if choices.get("yard_auto", True) else "false"), "-p", "yard_library:=" + str(yard_library)]
        if yard_game_version:
            command += ["-p", "yard_game_version:=" + str(yard_game_version)]
    return command


def game_file_version(game):
    """The game's exe version, FileMajor.FileMinor.FileBuild.FilePrivate of bin/win_x64/eurotrucks2.exe: the
    yard library's folder name (map_lane_provider names it so, LaneGraph.cs GameVersion). "" when unreadable."""
    exe = str(Path(game) / "bin" / "win_x64" / "eurotrucks2.exe")
    try:
        version = C.WinDLL("version")
        version.GetFileVersionInfoSizeW.argtypes = [W.LPCWSTR, C.POINTER(W.DWORD)]
        version.GetFileVersionInfoSizeW.restype = W.DWORD
        version.GetFileVersionInfoW.argtypes = [W.LPCWSTR, W.DWORD, W.DWORD, C.c_void_p]
        version.GetFileVersionInfoW.restype = W.BOOL
        version.VerQueryValueW.argtypes = [C.c_void_p, W.LPCWSTR, C.POINTER(C.c_void_p), C.POINTER(W.UINT)]
        version.VerQueryValueW.restype = W.BOOL
        size = version.GetFileVersionInfoSizeW(exe, None)
        if not size:
            return ""
        data = C.create_string_buffer(size)
        if not version.GetFileVersionInfoW(exe, 0, size, data):
            return ""
        info, length = C.c_void_p(), W.UINT()
        if not version.VerQueryValueW(data, "\\", C.byref(info), C.byref(length)) or length.value < 52 or not info.value:
            return ""
        fixed = C.cast(info, C.POINTER(W.DWORD * 13)).contents   # VS_FIXEDFILEINFO
        if fixed[0] != 0xFEEF04BD:
            return ""
        return f"{fixed[2] >> 16}.{fixed[2] & 0xFFFF}.{fixed[3] >> 16}.{fixed[3] & 0xFFFF}"
    except (OSError, AttributeError, ValueError):
        return ""


YARD_INDEX_VERSION = 5   # map_lane_provider YardExport.IndexVersion


def yard_library_ready(root, game_version):
    """Whether the yard library of this game version is there (its index.json, written last) in the format the
    planner reads."""
    try:
        index = json.loads((Path(root) / game_version / "index.json").read_text(encoding="utf-8"))
        return bool(game_version) and index.get("version") == YARD_INDEX_VERSION
    except (OSError, ValueError):
        return False


def yard_export_command(dotnet, provider, game, root):
    """map_lane_provider's yard library export (C8): every company yard of the game's map into
    <root>/<the game's exe version>/ (about 3 minutes; a temporary folder renamed when complete; one summary
    JSON line, status "written" or "up to date")."""
    return [str(dotnet), str(provider), "--game", str(game), "--export-yard-library", str(root)]


def map_files_command(path_file):
    """The map files node's command line (ets2_autonomy map_files, P1-10): every version of the
    provider's follow output (the lane file, the lanes beside it, the route and the scene) whole on its
    latched topic (/ets2/map/lane_file/{main,left,right}, /ets2/map/route, /ets2/map/scene), so a
    recording has the files drive_speed and the planner read at each moment."""
    return ["ros2", "run", "ets2_autonomy", "map_files", "--ros-args", "-p", "path_file:=" + str(path_file)]


# `ros2 param set` gives up after a 0.5 s discovery spin and 1 s of waiting for the node (its --timeout
# default) and says "Node not found" although the node runs: right after each start of the 2026-12-01
# drives (param.log 01:07:34, 02:30:31, 11:08:20, the relay's camera_enabled, 8-24 s after the set was
# spawned on a busy machine with no ros2 daemon yet). It waits PARAM_WAIT_S for the node now, and a set
# that still fails is sent again PARAM_RETRY_S later, PARAM_TRIES times in all (drive_speed's switches).
PARAM_WAIT_S = 10
PARAM_TRIES = 3
PARAM_RETRY_S = 2
# The relay's camera/lidar state is compared with the choice only after its 1 Hz lines have run this long.
RELAY_SETTLE_S = 3


def param_set_command(node, name, value):
    """`ros2 param set` of one parameter on a running node, waiting up to PARAM_WAIT_S for the node."""
    return ["ros2", "param", "set", "--timeout", str(PARAM_WAIT_S), node, name, value]


def param_set_result(lines):
    """"ok" when `ros2 param set` said it set the parameter, else why not: its last line that says
    something (not Fast DDS's shared memory notices), or that it said nothing."""
    if any(line.startswith("Set parameter successful") for line in lines):
        return "ok"
    said = [line.strip() for line in lines if line.strip() and "RTPS_TRANSPORT_SHM" not in line]
    return said[-1] if said else "응답 없음"


def drive_speed_parameter_command(name, on):
    """A switch changed while drive_speed runs: one of its run-time bool parameters."""
    return param_set_command("/ets2_drive_speed", name, "true" if on else "false")


def limit_preview_command(on):
    """The stop switch changed while drive_speed runs: its limit_preview, a run-time parameter."""
    return drive_speed_parameter_command("limit_preview", on)


def describe_assist_choices(choices, policy_model=None):
    """One Korean phrase for the log: what the switches are now (the policy only when not off)."""
    text = f"운전 {DRIVING_NAMES[driving_of(choices)]}, "
    if note := driving_note(choices):
        text = f"운전 {DRIVING_NAMES[driving_of(choices)]} ({note}), "
    text += (f"{STOPS_NAME} {'켬' if choices.get('stops') else '끔'}, "
            f"추월·복귀 자동 {'켬' if choices.get('overtake_auto') else '끔'}")
    policy = choices.get("policy", "off")
    if policy in ("shadow", "command"):
        text += f", 학습 정책 {POLICY_NAMES[policy]}"
        if not Path(policy_model or POLICY_MODEL).is_file():
            text += "(모델 파일이 없어 끈 채로 띄움)"
    if choices.get("junction_paths"):
        text += f", {JUNCTION_PATHS_NAME} 켬"
    if choices.get("turn_conflicts"):
        text += f", {TURN_CONFLICTS_NAME} 켬"
    if not choices.get("yard_auto", True):
        text += f", {YARD_AUTO_NAME} 끔"
    return text


def foxglove_listening():
    """A LISTEN socket on the Foxglove port, from the TCP table: a connect probe made the
    server log "handshake failed" every second (2026-10-21)."""
    iphlpapi = C.WinDLL("iphlpapi")
    size = W.DWORD(0)
    iphlpapi.GetExtendedTcpTable(None, C.byref(size), False, 2, 3, 0)  # AF_INET, TCP_TABLE_OWNER_PID_LISTENER
    buffer = C.create_string_buffer(size.value)
    if iphlpapi.GetExtendedTcpTable(buffer, C.byref(size), False, 2, 3, 0) != 0:
        return False
    count = C.cast(buffer, C.POINTER(W.DWORD))[0]
    rows = C.cast(C.addressof(buffer) + 4, C.POINTER(W.DWORD * 6))  # state, local addr, local port, remote addr, remote port, pid
    return any(socket.ntohs(rows[i][2] & 0xFFFF) == FOXGLOVE_PORT for i in range(count))




class SessionLog:
    """Every child line, one file per source in one directory per bridge start. The relay's
    1 Hz status JSON is kept once per 5 s; all other lines are kept."""
    def __init__(self, root=LOG_ROOT):
        self.directory = root / datetime.now().strftime("%Y%m%d-%H%M%S")
        self.directory.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.files, self.last_status = {}, 0.0

    def write(self, source, line):
        now = time.time()
        with self.lock:
            if self.files is None:
                return
            if source == "relay" and line.startswith("{") and '"sent_bundles"' in line:
                if now - self.last_status < 5:
                    return
                self.last_status = now
            try:  # A full disk must not stop the reader that drains the child's pipe.
                file = self.files.get(source)
                if file is None:
                    file = self.files[source] = (self.directory / f"{source}.log").open("a", encoding="utf-8", buffering=1)
                file.write(time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now % 1 * 1000):03d} {line}\n")
            except OSError:
                pass

    def close(self):
        with self.lock:
            for file in (self.files or {}).values():
                file.close()
            self.files = None


class Controller:
    """All state transitions run on one worker; snapshots report observed state."""
    def __init__(self, config=BRIDGE_ROOT / "config" / "bridge.local.json"):
        self.config = Path(config).resolve()
        self.mutex = K.CreateMutexW(None, False, "Local\\ETS2AutonomyLab.Launcher")
        self.show = K.CreateEventW(None, False, False, "Local\\ETS2AutonomyLab.Launcher.Show")
        if not self.mutex or not self.show:
            raise C.WinError(C.get_last_error())
        if K.WaitForSingleObject(self.mutex, 0) not in (0, 0x80):
            K.SetEvent(self.show)
            K.CloseHandle(self.show)
            K.CloseHandle(self.mutex)
            raise FileExistsError("Launcher is already open")
        self.commands, self.lines = queue.Queue(), queue.Queue()
        self.lock = threading.Lock()
        self.logs = deque(maxlen=80)
        # A launcher that was killed left the game's main thread pinned to one core.
        try:
            restored = cpu_layout.restore_leftover()
            if restored is not None:
                self.logs.append("CPU 배치: 지난 런처가 되돌리지 못한 배치를 되돌렸습니다." if restored else
                                 "CPU 배치: 지난 런처의 배치 기록을 지웠습니다(그 게임은 이미 종료됨).")
        except OSError as error:
            self.logs.append(f"CPU 배치: 지난 런처의 배치를 되돌리지 못했습니다: {error} "
                             "(py -3 apps/launcher/cpu_layout.py --restore)")
        # Killed ROS processes leave Fast DDS shared-memory files behind (28 GB by 2026-11).
        files, size = remove_stale_shm(fastdds_shm_directory())
        if files:
            self.logs.append(f"Fast DDS: 남은 공유 메모리 파일 {files}개({size / 2**20:.0f} MiB)를 지웠습니다.")
        self.state ={"phase": "stopped", "message": "중지됨", "game": "확인 중", "relay": {}, "foxglove": False,
                      "sensors": {"camera": False, "lidar": False}, "assist": "off", "assist_note": "", "log_dir": "",
                      "recording": {"phase": "idle"}, "recording_error": "", "destination": None, "vehicle": None, "mass": None}
        self.relay = self.foxglove = self.drive = self.follow = self.sensor_change = self.job = self.hud = self.planner = self.occupancy = None
        self.map_files = None
        # The yard library's export (map_lane_provider --export-yard-library, when the game version's folder is
        # missing), the game's exe version (drive_speed's yard_game_version) and what the export needs.
        self.yard_export = None
        self.yard_game_version = ""
        self.yard_export_args = None
        self.relay_stop = self.drive_stop_event = self.planner_stop_event = None
        self.planner_path = None  # the lane file the planner was started with (for a restart)
        self.assist_choices = load_assist_choices()
        self.relay_restart = False  # the game session changed: start a new relay once the game is ready
        self.recording = self.session_log = None
        self.readers = []
        self.desired = self.assist_started = False
        # Rendered sensors the relay may run (its camera_enabled / lidar_enabled), and the last
        # try to set them: the relay's 1 Hz line reports what it applies.
        self.sensors = {"camera": False, "lidar": False}
        self.sensor_tries, self.sensor_try_at = 0, 0.0
        self.last_relay = 0.0
        self.truck_wait = False  # the relay waits for the game to load a truck
        self.relay_reported_at = None  # the current relay's first 1 Hz line (its first ones show defaults)
        # drive_speed's run-time parameters being set (_want_parameter): (node, name) -> the value wanted,
        # the value in flight, tries so far, when to send next, the process sending it and its output;
        # pid -> (node, name).
        self.param_wanted, self.param_pids = {}, {}
        # The engage mode changed while drive_speed was armed: it restarts with the new mode once released.
        self.drive_restart = False
        self.planner_restart = False   # who decides the driving changed: the planner restarts with drive_speed
        self.last_route = 0.0  # the provider's route file read for the status (every 2 s)
        self.layout = None
        self.last_layout = self.last_listen = 0.0
        self.listening = False
        self.closed = threading.Event()
        self.worker = threading.Thread(target=self._loop, daemon=False)
        self.worker.start()

    def request(self, action, **values):
        self.commands.put((action, values))

    def snapshot(self):
        with self.lock:
            return {**self.state, "logs": list(self.logs)}

    def update(self, **values):
        with self.lock:
            self.state.update(values)

    def log(self, line, persist=True):
        with self.lock:
            self.logs.append(line)
        if persist and self.session_log:
            self.session_log.write("launcher", line)

    def spawn(self, command, source, extra_flags=0):
        process = self.job.popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                                 bufsize=1, creationflags=subprocess.CREATE_NO_WINDOW | extra_flags)
        session = self.session_log
        def read():
            with process.stdout:
                for line in process.stdout:
                    line = line.rstrip()
                    self.lines.put((source, process.pid, line))
                    if session:
                        session.write(source, line)
            self.lines.put((source, process.pid, None))  # End of output, after its last line.
        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        self.readers.append(reader)
        return process

    def _start(self, camera=False, lidar=False):
        """The relay with the configured rig (cameras and LiDAR render only when enabled and
        subscribed), then the cruise-button standby."""
        if self.desired or self.relay:
            return
        if not shutil.which("ros2"):
            raise RuntimeError("ROS 2 환경이 없습니다. apps/launch.cmd(pixi run launcher)로 실행해 주세요.")
        if not RELAY.is_file():
            raise RuntimeError("릴레이가 빌드되지 않았습니다. 저장소에서 pixi run build를 먼저 실행해 주세요.")
        if not self.config.is_file():
            raise RuntimeError("bridge/configure.py를 먼저 실행해 로컬 설정을 만들어 주세요.")
        settings = json.loads(self.config.read_text(encoding="utf-8"))
        if Client(timeout=0.5).tier()["tier"] != 0:
            raise RuntimeError("다른 수집 또는 리그가 실행 중입니다. 기존 작업을 먼저 중지해 주세요.")
        if foxglove_listening():
            raise RuntimeError(f"127.0.0.1:{FOXGLOVE_PORT}을 이미 다른 프로세스가 쓰고 있습니다. 기존 Foxglove 서버를 먼저 종료해 주세요.")
        self.desired = True
        self.assist_started = False
        self.sensors, self.sensor_tries = {"camera": bool(camera), "lidar": bool(lidar)}, 0
        self.started = time.monotonic()
        self.session_log = SessionLog()
        self.update(sensors=dict(self.sensors), assist="off", assist_note="", log_dir=str(self.session_log.directory), vehicle=None, mass=None)
        self.log(f"주행 설정({CHOICES.name}): {describe_drive_choices(self.assist_choices)}; {describe_assist_choices(self.assist_choices)}.")
        placement = settings.get("cpu_layout", True)
        plan = None
        if placement:
            try:
                plan = cpu_layout.Plan()
            except OSError as error:
                self.log(f"CPU 배치 건너뜀: {error}")
        self.job = Job(plan.helpers if plan else 0)
        self.recording = BagRecording(self.config, self.job)
        self.update(phase="starting", message="Foxglove 서버와 게임 릴레이를 시작합니다.", relay={}, foxglove=False)
        self.foxglove = self.spawn(["ros2", "run", "foxglove_bridge", "foxglove_bridge", "--ros-args",
                                    "--params-file", str(BRIDGE_ROOT / "config" / "foxglove.yaml"),
                                    "-p", "address:=" + str(settings.get("foxglove_address", "127.0.0.1")), "-p", f"port:={FOXGLOVE_PORT}"], "foxglove")
        self._parallel_passes()
        self._spawn_relay()
        self.update(phase="connecting", message="게임 릴레이의 첫 상태 보고를 기다립니다.")
        if plan:
            try:
                self.layout = cpu_layout.Layout(Client(timeout=1).request("ping")["pid"],
                                                LoaderClient(timeout=1).status()["sdk_thread_id"])
                self.layout.refresh()
                self.log("CPU 배치: " + self.layout.plan.describe())
            except Exception as error:
                self.layout = None
                self.log(f"CPU 배치 건너뜀: {error}")

    def _spawn_relay(self):
        if self.relay_stop:
            self.relay_stop.close()
        self.relay_stop = StopEvent("relay")
        command = [str(RELAY), str(write_relay_config(self.config)), self.relay_stop.name, "--ros-args",
                   "-p", f"camera_enabled:={str(self.sensors['camera']).lower()}",
                   "-p", f"lidar_enabled:={str(self.sensors['lidar']).lower()}"]
        self.relay = self.spawn(command, "relay")
        # A restarted relay gets the same 35 s for its first report as the first one, and the
        # previous relay's last report must not count as the new one's.
        self.started = self.last_relay = time.monotonic()
        self.relay_reported_at = None
        self.truck_wait = False
        self.update(relay={})
        self.relay_restart = False

    def _parallel_passes(self):
        """Render passes recorded on several cores (docs/28 §11.21). Independent of the bridge
        lease, and its first .text scan + hook install takes ~3-4 s on the single-instance ot
        pipe, so it runs before the relay claims the lease and starts its 3 s heartbeat."""
        try:
            if not json.loads(self.config.read_text(encoding="utf-8")).get("parallel_passes", True):
                return
            Client(timeout=10).request("parallel_passes", mode="parallel", order="concurrent")
            self.log("렌더 패스 동시 기록 켬")
        except Exception as error:
            self.log(f"렌더 패스 동시 기록을 켜지 못했습니다: {error}")

    def _release_drive(self, timeout=3):
        """Disarm through the GT node's stop event; kill only if it does not exit."""
        if self.drive and self.drive.poll() is None:
            self.drive_stop_event.set()
            try:
                self.drive.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                # self.drive is `ros2 run` (ros2.exe -> python ros2-script.py -> drive_speed.exe):
                # killing it alone leaves the node driving until the job closes. Kill the node
                # and the wrappers; the core then releases on the 200 ms command window.
                for pid in reversed(cpu_layout.descendants(self.drive.pid)):
                    terminate(pid)
                self.drive.kill()
                self.drive.wait(timeout=3)
        if self.drive_stop_event:
            self.drive_stop_event.close()
        self.drive = self.drive_stop_event = None

    def _stop_follow(self):
        if self.follow and self.follow.poll() is None:
            self.follow.terminate()
            self.follow.wait(timeout=3)
        self.follow = None

    def _drive_cruise(self):
        """Resident assistance: the map provider follows the truck and drive_speed waits for its engage
        input: the autopilot (the default) on the pad's LB+RT, also at a standstill, at the road's limit
        plus the offset to the GPS destination; cruise mode on the game's cruise control button at its
        speed. The same input disengages."""
        dotnet = PROJECT_ROOT / "research" / "tools" / "dotnet10" / "dotnet.exe"
        provider = BRIDGE_ROOT / "build" / "map_lane_provider" / "Release" / "net10.0" / "map_lane_provider.dll"
        if not dotnet.is_file() or not provider.is_file():
            # Only the assistance needs the lane file: the relay and Foxglove keep running.
            missing = "research/tools/dotnet10/dotnet.exe" if not dotnet.is_file() else "지도 provider 빌드"
            self.log(f"주행 보조 끔: {missing}가 없습니다. 저장소에서 research/tools/dotnet10/dotnet.exe build "
                     "bridge/map_lane_provider/map_lane_provider.csproj -c Release --disable-build-servers로 빌드한 뒤 "
                     "중지·시작해 주세요(bridge/map_lane_provider/README.md). 릴레이와 Foxglove는 계속 돕니다.")
            self.update(assist="missing")
            return
        output = BRIDGE_ROOT / "recordings" / "gt-path" / "follow-lane.json"
        output.parent.mkdir(parents=True, exist_ok=True)
        game = Path(LoaderClient(timeout=2).status()["module_path"]).parents[4]
        # The game's GPS route (read into follow-lane.route.json) picks the exit at each junction;
        # without a GPS destination the file says "no route" and the walker keeps its default rule.
        route = output.with_name(output.stem + ".route.json")
        self.follow = self.spawn([str(dotnet), str(provider), "--game", str(game), "--follow", "--game-route", "--route", str(route),
                                  "--out", str(output)], "follow")
        # The yard mode's library for this game version (drive_speed reads it, retrying every 10 s).
        self.yard_game_version = game_file_version(game)
        self.yard_export_args = (dotnet, provider, game)
        self._yard_library()
        self.drive_stop_event = StopEvent("drive")
        # With the stop switch on, its speed limit preview too (a change later: _apply_assist_choices).
        self.drive = self.spawn(drive_speed_command(output, self.assist_choices, self.drive_stop_event.name,
                                                    self.session_log.directory / "disengage.jsonl", YARD_LIBRARY, self.yard_game_version), "drive")
        # HUD marks from the assistance state, apart from the control loop (ends with the job).
        self.hud = self.spawn(["ros2", "run", "ets2_autonomy", "hud", "--ros-args", "-p", "path_file:=" + str(output)], "hud")
        # Behavior tree and lane change state machine (Foxglove status board, /ets2/planning/behavior).
        # It commands the turn signal for its own lane changes (a route exit's lane; overtaking
        # only proposes): drive_speed presses the lever and changes lanes 3 s later when the gap allows.
        # The two switches (stops; automatic overtaking and keep right) are its parameters: a
        # change restarts only this process (_apply_assist_choices).
        self.planner_path = output
        self._spawn_planner()
        # LiDAR occupancy fused with GT traffic: it asks for the range images and beam tables, which
        # render only while LiDAR is checked; without it the node idles (blocked_m NaN).
        self.occupancy = self.spawn(["ros2", "run", "ets2_autonomy", "occupancy", "--ros-args", "-p", "path_file:=" + str(output)], "occupancy")
        # The provider's files whole on latched topics for recordings (map.log: a line a minute with the
        # versions and bytes sent per file). drive_speed and the planner write their reasons themselves
        # (/ets2/drive/debug, /ets2/planning/debug, on by default).
        self.map_files = self.spawn(map_files_command(output), "map")
        self.update(assist="standby")

    def _restart_drive(self):
        """drive_speed again with the choices (a new engage mode, or who decides the driving: the planner too),
        the provider and the others left running."""
        self._release_drive()
        if self.planner_restart:
            self._stop_planner(timeout=NEURAL_CLOSE_S)
            self._spawn_planner()
            self.planner_restart = False
        self.drive_restart = False
        self.drive_stop_event = StopEvent("drive")
        events = self.session_log.directory / "disengage.jsonl" if self.session_log else None
        self.drive = self.spawn(drive_speed_command(self.planner_path, self.assist_choices, self.drive_stop_event.name, events,
                                                    YARD_LIBRARY, self.yard_game_version), "drive")
        self.update(assist="standby")
        self._yard_library()   # now the autopilot: its yard library, exported when missing

    def _yard_library(self):
        """The yard mode's library (C8) of the game's exe version: said when it is there; else exported in the
        background (map_lane_provider --export-yard-library, about 3 minutes, yards.log) while the autopilot
        and the yard switch are on. drive_speed looks for it every 10 s (the newest folder with a warning when
        the game's is missing; never refused)."""
        if (engage_of(self.assist_choices) != "autopilot" or not self.assist_choices.get("yard_auto", True) or not self.yard_export_args
                or not self.job):
            return
        version = self.yard_game_version
        if yard_library_ready(YARD_LIBRARY, version):
            self.log(f"야드: 게임 {version}의 야드 목록을 씁니다({YARD_LIBRARY / version}).")
            return
        if self.yard_export and self.yard_export.poll() is None:
            return
        what = f"게임 {version}의 야드 목록이 없어" if version else "게임 버전을 읽지 못해"
        self.log(f"야드: {what} 지도 provider로 만듭니다(약 3분, yards.log). 끝나면 주행 노드가 읽습니다.")
        try:
            YARD_LIBRARY.mkdir(parents=True, exist_ok=True)
        except OSError as error:
            self.log(f"야드: 야드 목록 폴더를 만들지 못했습니다: {error}")
            return
        dotnet, provider, game = self.yard_export_args
        self.yard_export = self.spawn(yard_export_command(dotnet, provider, game, YARD_LIBRARY), "yards")

    def _drive_armed(self):
        """Whether the relay's last fresh report shows drive_speed's axes armed (unknown: armed)."""
        relay, age = self.snapshot()["relay"], time.monotonic() - self.last_relay
        mask, _ = observed_drive(relay, age)
        return bool(mask) or not (relay and age < 2)

    def _restart_drive_if_released(self):
        """A new engage mode chosen while armed: drive_speed restarts with it once the relay reports it released."""
        if self.drive_restart and self.drive and self.drive.poll() is None and not self._drive_armed():
            self._restart_drive()
            self.log("주행 방식: 주행 보조가 해제돼 주행 노드를 새 방식으로 다시 띄웠습니다.")

    def _apply_drive_choices(self, engage, offset_unit, offset_value):
        """The engage mode and the autopilot's offset: remembered for the next launcher run. While the
        assistance runs, a new offset is set on drive_speed (speed_offset_percent, speed_offset_kmh); a new
        engage mode restarts drive_speed when nothing is armed (else once released, _observe) and the
        planner (the autopilot's destination stop)."""
        before = self.assist_choices
        unit, value = clean_offset(offset_unit, offset_value)
        engage = engage if engage in ENGAGE_NAMES else DEFAULT_ENGAGE
        self.assist_choices = {**before, "engage": engage, "offset_unit": unit, "offset_value": value}
        engage_changed = engage != engage_of(before)
        offset_changed = offset_parameters(self.assist_choices) != offset_parameters(before)
        error = save_assist_choices(self.assist_choices)
        line = f"주행 방식: {describe_drive_choices(self.assist_choices)}."
        if self.planner_path and self.job:  # the assistance was started
            if engage_changed:
                self._stop_planner()
                self._spawn_planner()
                if self.drive and self.drive.poll() is None and self._drive_armed():
                    self.drive_restart = True
                    line += " 주행 보조가 켜져 있어 해제되면 주행 노드를 새 방식으로 다시 띄웁니다."
                else:
                    self._restart_drive()
                    line += " 주행 노드와 판단 노드를 새 방식으로 다시 띄웠습니다."
            elif offset_changed and engage == "autopilot":
                if self.drive and self.drive.poll() is None:
                    for name, text in offset_parameters(self.assist_choices):
                        self._want_parameter("/ets2_drive_speed", name, text)
                    line += " 주행 노드에 목표 속도를 보냈습니다."
                else:
                    line += " 주행 노드가 떠 있지 않아 다음에 띄울 때 적용합니다."
                if neural_mode(self.assist_choices) != "off" and self.planner and self.planner.poll() is None:
                    for name, text in offset_parameters(self.assist_choices):
                        self._want_parameter("/ets2_planner", name, text)
                    line += " 판단 노드(신경망)에도 보냈습니다."
        else:
            line += " 주행 보조가 켜질 때 적용합니다."
        self.log(line + (f" (선택을 저장하지 못했습니다: {error})" if error else ""))

    def _apply_driving(self, driving):
        """Who decides the driving: remembered for the next launcher run. The planner and drive_speed take it
        when they start: while the assistance runs both restart, when nothing is armed (else once released)."""
        before = driving_of(self.assist_choices)
        self.assist_choices = {**self.assist_choices, "driving": driving}
        now = driving_of(self.assist_choices)
        if now == before:
            return
        error = save_assist_choices(self.assist_choices)
        note = driving_note(self.assist_choices)
        line = f"운전: {DRIVING_NAMES[now]}" + (f" ({note})." if note else ".")
        if self.planner_path and self.job:  # the assistance was started
            self.planner_restart = True
            if self.drive and self.drive.poll() is None and self._drive_armed():
                self.drive_restart = True
                line += " 주행 보조가 켜져 있어 해제되면 바꿉니다."
            else:
                self._restart_drive()
                line += " 판단 노드와 주행 노드를 다시 띄웠습니다."
        else:
            line += " 주행 보조가 켜질 때 적용합니다."
        self.log(line + (f" (선택을 저장하지 못했습니다: {error})" if error else ""))

    def _spawn_planner(self):
        if self.planner_stop_event:
            self.planner_stop_event.close()
        self.planner_stop_event = StopEvent("planner")
        self.planner = self.spawn(planner_command(self.planner_path, self.assist_choices, self.planner_stop_event.name), "planner")

    def _stop_planner(self, timeout=3):
        """Through its stop event; kill the `ros2 run` wrappers and the node only if it does not exit."""
        if self.planner and self.planner.poll() is None:
            self.planner_stop_event.set()
            try:
                self.planner.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                for pid in reversed(cpu_layout.descendants(self.planner.pid)):
                    terminate(pid)
                self.planner.kill()
                self.planner.wait(timeout=3)
        if self.planner_stop_event:
            self.planner_stop_event.close()
        self.planner = self.planner_stop_event = None

    def _apply_assist_choices(self, stops, overtake_auto, policy="off", junction_paths=False, yard_auto=None, turn_conflicts=None):
        """The assistance switches: remembered for the next launcher run, and while the assistance
        runs, the planner alone restarts with them (drive_speed, the provider and the relay go on).
        A planner started with the stops off cancels a stop the previous one left in drive_speed.
        drive_speed's part of the stop switch (the speed limit preview and the junction speed cap) is
        set on the running node when that switch changed; the wide junction turns switch is drive_speed's
        alone: set on it, the planner left running when only that one changed. The yard switch (yard_auto; None:
        unchanged) is drive_speed's yard parameter, set the same way; turned on, the library is exported when
        it is missing. The turn conflicts switch (turn_conflicts; None: unchanged) is drive_speed's alone, set
        the same way."""
        before = self.assist_choices
        yard_auto = before.get("yard_auto", True) if yard_auto is None else bool(yard_auto)
        stops_changed = bool(stops) != bool(before.get("stops"))
        paths_changed = bool(junction_paths) != bool(before.get("junction_paths"))
        yard_changed = yard_auto != bool(before.get("yard_auto", True))
        turn_conflicts = bool(before.get("turn_conflicts")) if turn_conflicts is None else bool(turn_conflicts)
        conflicts_changed = turn_conflicts != bool(before.get("turn_conflicts"))
        planner_changed = (stops_changed or bool(overtake_auto) != bool(before.get("overtake_auto"))
                           or (policy if policy in POLICY_NAMES else "off") != before.get("policy", "off"))
        self.assist_choices = {**before, "stops": bool(stops), "overtake_auto": bool(overtake_auto),
                               "policy": policy if policy in POLICY_NAMES else "off", "junction_paths": bool(junction_paths),
                               "yard_auto": yard_auto, "turn_conflicts": turn_conflicts}
        error = save_assist_choices(self.assist_choices)
        what = describe_assist_choices(self.assist_choices)
        if self.planner_path and self.job:  # the assistance was started (also when the planner exited since)
            line = f"판단: {what}."
            if planner_changed or not (paths_changed or yard_changed or conflicts_changed):
                self._stop_planner()
                self._spawn_planner()
                line += " 판단 노드를 다시 시작했습니다."
            if self.drive and self.drive.poll() is None:
                # drive_speed says "Speed limit preview on/off", "Junction speed cap on/off" and "Junction
                # wide turns on/off" in drive.log when it takes them; the log shows each set's outcome
                # (param: ... 설정함 / 설정 실패, _param_set_done).
                if stops_changed:
                    self._want_parameter("/ets2_drive_speed", "limit_preview", bool(stops))
                    self._want_parameter("/ets2_drive_speed", "junction_speed_cap", bool(stops))
                    line += f" 주행 노드에 제한속도 예고·교차로 감속 {'켜기' if stops else '끄기'}를 보냈습니다."
                if paths_changed:
                    self._want_parameter("/ets2_drive_speed", "junction_paths", bool(junction_paths))
                    line += f" 주행 노드에 {JUNCTION_PATHS_NAME} {'켜기' if junction_paths else '끄기'}를 보냈습니다."
                if yard_changed:
                    self._want_parameter("/ets2_drive_speed", "yard", yard_auto)
                    line += f" 주행 노드에 {YARD_AUTO_NAME} {'켜기' if yard_auto else '끄기'}를 보냈습니다."
                if conflicts_changed:
                    self._want_parameter("/ets2_drive_speed", "turn_conflicts", turn_conflicts)
                    line += f" 주행 노드에 {TURN_CONFLICTS_NAME} {'켜기' if turn_conflicts else '끄기'}를 보냈습니다."
            elif paths_changed or yard_changed or conflicts_changed:
                line += " 주행 노드가 떠 있지 않아 다음에 띄울 때 적용합니다."
            if yard_changed and yard_auto:
                self._yard_library()
        else:
            line = f"판단: {what}. 주행 보조가 켜질 때 적용합니다."
        self.log(line + (f" (선택을 저장하지 못했습니다: {error})" if error else ""))

    def _want_parameter(self, node, name, on):
        """Set a parameter on a running node (drive_speed's switches: a bool; the autopilot's offset: its
        text, "10.0"): one `ros2 param set` at a time per parameter; a newer value waits for the one in
        flight and is sent after it. A set that fails is sent again PARAM_RETRY_S later, PARAM_TRIES times
        in all (_param_set_done)."""
        value = ("true" if on else "false") if isinstance(on, bool) else str(on)
        entry = self.param_wanted.get((node, name))
        pid = entry["pid"] if entry else None
        self.param_wanted[(node, name)] = {"value": value, "tries": 0, "due": 0.0, "pid": pid, "sent": entry["sent"] if entry else None,
                                           "lines": entry["lines"] if entry else []}
        self._send_parameters(time.monotonic())

    def _send_parameters(self, now):
        """The wanted parameters that are due and have no set in flight; dropped once their node is gone."""
        for key, entry in list(self.param_wanted.items()):
            if entry["pid"] is not None or entry["due"] > now:
                continue
            if key[0] == "/ets2_drive_speed" and not (self.drive and self.drive.poll() is None):
                self.log(f"param: 주행 노드가 없어 {key[1]}={entry['value']} 설정을 그만둡니다.")
                del self.param_wanted[key]
                continue
            if key[0] == "/ets2_planner" and not (self.planner and self.planner.poll() is None):
                self.log(f"param: 판단 노드가 없어 {key[1]}={entry['value']} 설정을 그만둡니다.")
                del self.param_wanted[key]
                continue
            process = self.spawn(param_set_command(key[0], key[1], entry["value"]), "param")
            entry.update(pid=process.pid, sent=entry["value"], lines=[], tries=entry["tries"] + 1)
            self.param_pids[process.pid] = key

    def _param_set_done(self, pid, now):
        """A `ros2 param set` ended: its outcome in the log; a newer value is sent now, a failed one again
        PARAM_RETRY_S later (PARAM_TRIES in all)."""
        key = self.param_pids.pop(pid, None)
        entry = self.param_wanted.get(key) if key else None
        if not entry or entry["pid"] != pid:
            return
        entry["pid"] = None
        what = f"{ {'/ets2_drive_speed': '주행 노드', '/ets2_planner': '판단 노드'}.get(key[0], key[0])} {key[1]}={entry['sent']}"
        result = param_set_result(entry["lines"])
        if entry["value"] != entry["sent"]:  # a newer value was asked for meanwhile
            entry.update(tries=0, due=0.0)
            self.log(f"param: {what} {'설정함' if result == 'ok' else '설정 실패'}, 새 값 {entry['value']}을 보냅니다.")
        elif result == "ok":
            self.log(f"param: {what} 설정함" + (f"({entry['tries']}번째 시도)" if entry["tries"] > 1 else "") + ".")
            del self.param_wanted[key]
        elif entry["tries"] < PARAM_TRIES:
            entry["due"] = now + PARAM_RETRY_S
            self.log(f"param: {what} 설정 실패({result}). {PARAM_RETRY_S}초 뒤 다시 보냅니다({entry['tries']}/{PARAM_TRIES}).")
        else:
            self.log(f"param: {what} 설정 실패({result}). {PARAM_TRIES}번 보냈습니다. 스위치를 다시 눌러 주세요(param.log, drive.log).")
            del self.param_wanted[key]
        self._send_parameters(now)

    def _apply_sensors(self, now):
        """Camera and LiDAR are runtime parameters of the relay. One `ros2 param set` at a time,
        until the relay's 1 Hz line reports the choice (three tries per choice). Not in the first
        RELAY_SETTLE_S of the relay's lines: they can show its defaults (on) before it has read its
        command line's choice (the 2026-12-01 drives: on in the first line, off 5 s later, no set)."""
        reported = (self.snapshot()["relay"].get("sensors") or {}).get("enabled")
        if (not self.relay or self.relay_restart or self.sensor_change or reported is None
                or now - self.last_relay > 2 or now - self.sensor_try_at < 3
                or self.relay_reported_at is None or now - self.relay_reported_at < RELAY_SETTLE_S):
            return
        name = next((name for name in ("camera", "lidar") if reported.get(name) != self.sensors[name]), None)
        if not name:
            self.sensor_tries = 0
            return
        if self.sensor_tries >= 3:
            return
        self.sensor_tries, self.sensor_try_at = self.sensor_tries + 1, now
        self.sensor_change = self.spawn(param_set_command("/ets2_relay", name + "_enabled", str(self.sensors[name]).lower()), "param")
        if self.sensor_tries == 3:
            self.log("param: 릴레이가 센서 설정을 반영하지 않습니다. param.log와 relay.log를 확인해 주세요.")

    def _record(self, action):
        """The one recording button: the state topics, with the sensors on at its press (none when the relay
        reports this truck has no sensor calibration)."""
        if action == "record_start":
            state = self.snapshot()
            if state["phase"] != "running" or not self.recording:
                self.update(recording_error="브리지 연결 후 기록을 시작해 주세요.")
                return
            self.update(recording_error="")
            available = (state["relay"].get("sensors") or {}).get("available") is not False
            sensors = dict(self.sensors) if available else {"camera": False, "lidar": False}
            try:
                self.recording.start(bag_recording.recording_profile(sensors), sensors)
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                self.update(recording_error=str(error))
        elif self.recording:
            self.recording.stop()

    def _stop(self, phase="stopped", message="중지됨"):
        self.desired = False
        self.relay_restart = False
        self.update(phase="stopping", message="기록·주행 보조·릴레이를 정상 종료합니다.")
        errors = []
        try:
            if self.recording:
                self.recording.close()
                self.update(recording=self.recording.poll())
            self._release_drive()
            self._stop_planner(timeout=NEURAL_CLOSE_S)
            if self.relay_stop:
                self.relay_stop.set()
            if self.relay:
                try:
                    self.relay.wait(timeout=7)
                except subprocess.TimeoutExpired:
                    self.relay.kill()
                    self.relay.wait(timeout=3)
                    # The game's lease expires five seconds after its last heartbeat.
                    time.sleep(5.1)
        except Exception as error:
            errors.append(str(error))
        finally:
            if self.layout:  # Also when a step above failed: the affinities outlive the launcher.
                try:
                    self.layout.restore()
                except OSError as error:
                    errors.append(f"CPU 배치 복원 실패: {error} (py -3 apps/launcher/cpu_layout.py --restore)")
                self.layout = None
            if self.job:
                self.job.close()  # Foxglove, provider and anything left in the job end here.
            for process in (self.relay, self.foxglove, self.follow, self.sensor_change, self.hud, self.planner, self.occupancy, self.map_files,
                            self.yard_export):
                if process:
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        errors.append(f"PID {process.pid} 종료 확인 실패")
            if self.relay_stop:
                self.relay_stop.close()
            if self.planner_stop_event:
                self.planner_stop_event.close()
            self.planner_stop_event = self.planner_path = None
            self.drive_restart = self.planner_restart = False
            self.relay = self.foxglove = self.follow = self.sensor_change = self.job = self.relay_stop = self.hud = self.planner = self.occupancy = None
            self.map_files = self.yard_export = self.yard_export_args = None
            self.param_wanted, self.param_pids = {}, {}  # their processes ended with the job
        for reader in self.readers:
            reader.join(timeout=2)  # The last lines of each child reach its log file.
        self.readers = []
        if errors:
            self.log("; ".join(errors))
        if self.session_log:
            self.session_log.close()
            self.session_log = None
        self.update(phase="error" if errors else phase, foxglove=False, assist="off", destination=None,
                    message="; ".join(errors) if errors else message)

    def _observe(self):
        now = time.monotonic()
        while not self.lines.empty():
            source, pid, line = self.lines.get()
            # A drive_speed parameter's set: its lines kept for the outcome (param.log has them all).
            if source == "param" and pid in self.param_pids:
                if line is None:
                    self._param_set_done(pid, now)
                else:
                    entry = self.param_wanted.get(self.param_pids[pid])
                    if entry and entry["pid"] == pid:
                        entry["lines"].append(line)
                continue
            process = {"relay": self.relay, "foxglove": self.foxglove, "follow": self.follow,
                       "drive": self.drive, "param": self.sensor_change, "hud": self.hud, "planner": self.planner, "occupancy": self.occupancy,
                       "map": self.map_files, "yards": self.yard_export}.get(source)
            if not process or process.pid != pid:
                continue
            if line is None:
                if source == "param":
                    self.sensor_change = None
                continue
            if source == "relay":
                try:
                    data = json.loads(line)
                except ValueError:
                    data = None
                if isinstance(data, dict) and "sent_bundles" in data:
                    self.last_relay = now
                    if self.relay_reported_at is None:
                        self.relay_reported_at = now
                    self.truck_wait = False
                    self.update(relay=data)
                    continue
                if isinstance(data, dict) and data.get("waiting") == "truck":
                    if not self.truck_wait:
                        self.log("relay: 게임에 트럭이 로드되기를 기다립니다.", persist=False)
                    self.truck_wait, self.started = True, now
                    continue
            # The window shows events; drive's 1 Hz status and its reasons (what set the speed, the LCC MPC's
            # status), the provider's progress and the map files' minute summaries stay in the files.
            if source == "drive":
                self.update(**drive_vehicle(line))
            if (source == "drive" and line.startswith(("speed=", "Speed set by ", "LCC MPC: ", "Vehicle "))
                    or source == "follow" and '"error":"' not in line or source == "map" and line.startswith("Map files")):
                continue
            if source == "drive":
                self.update(assist_note="drive: " + line)
            self.log(source + ": " + line, persist=False)
        if self.hud and self.hud.poll() is not None:
            self.log(f"hud: HUD 노드 종료 (code={self.hud.returncode}), 게임 화면 표시가 멈춥니다. hud.log를 확인해 주세요.")
            self.hud = None
        if self.occupancy and self.occupancy.poll() is not None:
            self.log(f"occupancy: 점유 노드 종료 (code={self.occupancy.returncode}), 라이다 장애물 판단이 멈춥니다. occupancy.log를 확인해 주세요.")
            self.occupancy = None
        if self.planner and self.planner.poll() is not None:
            self.log(f"planner: 판단 노드 종료 (code={self.planner.returncode}), 상황판이 멈춥니다. planner.log를 확인해 주세요.")
            self.planner = None
        if self.map_files and self.map_files.poll() is not None:
            self.log(f"map: 지도 파일 기록 노드 종료 (code={self.map_files.returncode}), 기록에 차로·경로·scene 파일이 더 남지 않습니다. map.log를 확인해 주세요.")
            self.map_files = None
        if self.follow and self.follow.poll() is not None:
            self.log(f"follow: 지도 provider 종료 (code={self.follow.returncode}), LCC 차로가 더 늘지 않습니다. follow.log를 확인해 주세요.")
            self.follow = None
        if self.yard_export and self.yard_export.poll() is not None:
            code = self.yard_export.returncode
            self.log("야드: 야드 목록을 만들었습니다. 주행 노드가 10초 안에 읽습니다(drive.log의 Yard library 줄)." if code == 0 else
                     f"야드: 야드 목록 만들기 실패 (code={code}). yards.log를 확인해 주세요. 야드 자동은 목록이 생길 때까지 쉽니다.")
            self.yard_export = None
        if self.drive and self.drive.poll() is not None:
            code = self.drive.returncode
            self.log(f"drive: 주행 보조 대기 종료 (code={code}). 다시 쓰려면 중지 후 시작해 주세요.")
            self._release_drive()
            self._stop_follow()
            self.update(assist=f"exited:{code}")
        self._restart_drive_if_released()
        # Whether the game has a GPS destination (the provider's route file), for the status, every 2 s.
        if self.planner_path and now - self.last_route > 2:
            self.last_route = now
            self.update(destination=route_destination(self.planner_path.with_name(self.planner_path.stem + ".route.json")))
        self._apply_sensors(now)
        self._send_parameters(now)  # drive_speed's parameters due again after a failed set
        if self.recording:
            self.update(recording=self.recording.poll())
        if not self.desired:
            return
        if self.foxglove and self.foxglove.poll() is not None:
            raise RuntimeError(f"Foxglove 서버가 종료됐습니다 (code={self.foxglove.returncode}). 로그를 확인해 주세요.")
        if self.relay_restart:
            # The game is ready again once the core answers with the current truck configuration.
            try:
                Client(timeout=1).request("truck_config")
            except Exception:
                return
            self.log("relay: 게임이 준비돼 릴레이를 다시 시작합니다.")
            self._parallel_passes()
            self._spawn_relay()
            return
        if self.relay and self.relay.poll() is not None:
            code = self.relay.returncode
            if code == 3:
                # A save loaded or another truck: a new sensor session, started automatically. The
                # cruise standby keeps waiting and engages again on the cruise control button.
                self.log("relay: 게임 세션이 바뀌었습니다(세이브 불러오기·다른 트럭). 게임이 준비되면 릴레이를 자동으로 다시 시작합니다.")
                self.relay, self.relay_restart = None, True
                return
            message = ("실행이 종료됐습니다. 시작을 누르면 새 세션을 엽니다." if code == 0 else
                       "현재 차량과 센서 보정이 다릅니다. 설정의 rig를 확인해 주세요." if code == 2 else
                       "릴레이 종료: F11·게임 연결·relay.log를 확인해 주세요. 자동 재시작은 하지 않습니다.")
            self.log(f"relay: 종료 (code={code}) {message}")
            self._stop("stopped" if code == 0 else "error", message)
            return
        if self.layout and now - self.last_layout > 5:
            self.last_layout = now
            try:
                self.layout.refresh()  # New game threads and viewer windows.
            except OSError as error:
                self.log(f"CPU 배치 갱신 실패: {error}")
        if now - self.last_listen > 1:
            self.listening, self.last_listen = foxglove_listening(), now
        foxglove = self.listening
        relay = self.snapshot()["relay"]
        wait = relay_wait(now, self.last_relay, relay, self.started)
        if wait == "running":
            label = "게임 일시정지" if relay.get("paused") else "연결됨"
            self.update(phase="running", foxglove=foxglove, message=label)
            if not self.assist_started:
                self.assist_started = True  # Once per start: an exited standby is not respawned.
                self._drive_cruise()
        elif wait == "timeout":
            raise TimeoutError("게임 릴레이의 상태 보고가 없습니다. 게임과 relay.log를 확인해 주세요.")
        else:
            self.update(phase="connecting", foxglove=foxglove, message="게임에 트럭이 로드되기를 기다립니다." if self.truck_wait else
                        "게임 릴레이의 상태 보고를 기다립니다.")

    def _loop(self):
        last_game = 0.0
        try:
            while not self.closed.is_set():
                try:
                    action, values = self.commands.get(timeout=0.1)
                    if action == "close":
                        break
                    if action == "stop":
                        self._stop()
                    elif action == "start":
                        self._start(values.get("camera", False), values.get("lidar", False))
                    elif action == "sensors":
                        self.sensors = {"camera": bool(values.get("camera")), "lidar": bool(values.get("lidar"))}
                        self.sensor_tries = 0
                        self.update(sensors=dict(self.sensors))
                    elif action == "assist_choices":
                        self._apply_assist_choices(values.get("stops", False), values.get("overtake_auto", False),
                                                   values.get("policy", "off"), values.get("junction_paths", False), values.get("yard_auto"),
                                                   values.get("turn_conflicts"))
                    elif action == "drive_choices":
                        self._apply_drive_choices(values.get("engage"), values.get("offset_unit"), values.get("offset_value"))
                    elif action == "driving":
                        self._apply_driving(values.get("driving"))
                    elif action in ("record_start", "record_stop"):
                        self._record(action)
                except queue.Empty:
                    pass
                except Exception as error:
                    self.log(str(error))
                    self._stop("error", str(error))
                try:
                    self._observe()
                except Exception as error:
                    self.log(str(error))
                    self._stop("error", str(error))
                if time.monotonic() - last_game > 2:
                    try:
                        tier = Client(timeout=0.3).tier()["tier"]
                        self.update(game=f"연결됨 · Tier {tier}")
                    except Exception:
                        self.update(game="SDK 연결 없음 · 게임을 DX11로 실행해 주세요")
                    last_game = time.monotonic()
        finally:
            self._stop()
            self.closed.set()

    def close(self):
        self.request("close")
        self.worker.join()
        K.CloseHandle(self.show)
        K.CloseHandle(self.mutex)


def relay_wait(now, last_report, report, started, timeout=35):
    """"running" while the relay's 1 Hz line is fresh (under 3 s), "timeout" when the relay
    started (or restarted) more than `timeout` s ago without one, else "connecting"."""
    if now - last_report < 3 and report:
        return "running"
    return "timeout" if now - started > timeout else "connecting"


def observed_drive(relay, age):
    """A stale observation never presents an armed axis as enabled."""
    drive = relay.get("drive") if relay else None
    if not drive or age >= 2:
        return 0, "게임 상태 응답 대기"
    return (drive.get("axes", 0) if drive.get("armed") else 0), drive.get("reason", "")


def assist_status(engage, mask, reason, destination, restart_pending=False):
    """The assistance row while the standby runs: the axes the game reports armed, else what engages it,
    the game's destination (autopilot) and the last release reason; a new mode waiting for the release."""
    if mask:
        text = ("자율주행 중 · " if engage == "autopilot" else "") + f"ACC {'켜짐' if mask & 2 else '꺼짐'} · LCC {'켜짐' if mask & 1 else '꺼짐'}"
    elif engage == "autopilot":
        text = "자율주행 대기 중 · 게임에서 패드 LB+RT(서 있어도 됨)"
        text += {True: " · 목적지 있음", False: " · 목적지 없음(차로만 따라감)"}.get(destination, "")
    else:
        text = "크루즈 버튼 대기 중 · 게임에서 LB+RT"
    if not mask and reason:
        text += f" · 마지막 해제 {reason}"
    if restart_pending:
        text += " · 해제되면 새 방식으로 다시 띄움"
    return text


def drive_vehicle(line):
    """What a drive.log line says of the truck and trailer: the "Vehicle {...}" line and the 1 Hz line's mass."""
    if line.startswith("Vehicle {"):
        try:
            return {"vehicle": json.loads(line[len("Vehicle "):]), "mass": None}
        except ValueError:
            return {}
    if line.startswith("speed="):
        for word in line.split():
            if word.startswith("mass_t="):
                number, learning, _ = word[len("mass_t="):].partition("(learning)")
                try:
                    return {"mass": (float(number), not learning)}
                except ValueError:
                    return {}
    return {}


def vehicle_status(vehicle, mass):
    """The truck and trailer the controllers use, and which of the values are not this vehicle's own."""
    if not vehicle:
        return "주행 노드가 차량 제원을 받으면 표시합니다."
    text = f"{vehicle['truck'].removeprefix('vehicle.')} · {vehicle['axles']}축 · 축간거리 {vehicle['wheelbase_m']:g} m"
    if vehicle["trailers"]:
        text += (f"\n트레일러 {vehicle['trailers']}대 · 길이 {vehicle['trailer_length_m']:g} m · 축간거리 "
                 f"{vehicle['trailer_wheelbase_m']:g} m({'주행으로 맞춤' if vehicle['learnt'] else '바퀴 위치로 계산'})")
    else:
        text += "\n트레일러 없음"
    if mass and mass[1]:
        text += f" · 총중량 {mass[0]:.0f} t(주행으로 추정)"
    else:
        text += f" · 총중량 {vehicle['mass_t']:.0f} t(화물 정보로 계산)"
    missing = ([] if vehicle["powertrain"] else ["구동계"]) + ([] if vehicle.get("boxes", True) else ["트레일러 크기"])
    if missing:
        text += f"\n{', '.join(missing)} 정보를 받지 못해 기준 스카니아 값을 씁니다."
    return text


def settings_summary(config):
    """The rarely changed settings, as the next start will read them."""
    try:
        settings = relay_settings(json.loads(Path(config).read_text(encoding="utf-8")))
        duration = float(settings.get("duration_s", 60))
        limit = f"{duration / 3600:g}시간" if duration >= 3600 else f"{duration / 60:g}분" if duration >= 60 else f"{duration:g}초"
        return (f"센서 수집 rig {Path(str(settings.get('rig', ''))).stem or '없음'}\n"
                f"카메라 {float(settings.get('camera_hz', 30)):g} Hz · 라이다 {float(settings.get('lidar_hz', 10)):g} Hz"
                f" · 미리보기 {float(settings['preview_hz']):g} Hz(정지 {float(settings['preview_still_hz']):g} Hz)"
                f" · 라이다 기록 {float(settings['lidar_range_hz']):g} Hz(정지 {float(settings['lidar_range_still_hz']):g} Hz)"
                f" · 게임 미러 렌더 {'켬' if settings.get('native_mirrors', True) else '끔'}\n"
                f"CPU 배치 {'켬' if settings.get('cpu_layout', True) else '끔'} · 실행 제한 {limit}")
    except (OSError, ValueError, TypeError, AttributeError) as error:
        return f"설정 파일을 읽지 못했습니다: {error}"


def show_window(controller):
    import tkinter as tk
    from tkinter import font, ttk
    window = tk.Tk()
    window.title("유로파일럿 런처")
    window.geometry("780x815")
    window.minsize(660, 560)
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
        font.nametofont(name).configure(family="Malgun Gothic", size=10)
    style = ttk.Style(window)
    style.configure("Key.TLabel", foreground="#555555")
    style.configure("Note.TLabel", foreground="#666666")
    style.configure("Error.TLabel", foreground="#b3261e")
    style.configure("Strong.TLabel", font=("Malgun Gothic", 10, "bold"))
    style.configure("Primary.TButton", font=("Malgun Gothic", 10, "bold"), padding=(18, 3))
    frame = ttk.Frame(window, padding=(16, 12, 16, 10))
    frame.pack(fill="both", expand=True)
    frame.columnconfigure(1, weight=1)
    row = 0
    def key(text):
        ttk.Label(frame, text=text, style="Key.TLabel").grid(row=row, column=0, sticky="nw", padx=(0, 14), pady=2)
    def value(**options):
        label = ttk.Label(frame, **options)
        label.grid(row=row, column=1, sticky="w", pady=2)
        return label
    def rule():
        nonlocal row
        ttk.Separator(frame).grid(row=row, column=0, columnspan=3, sticky="ew", pady=8)
        row += 1

    # The one start/stop button, and the rendered sensors: the only choice that costs (GPU
    # renders and readback); state, input and the assistance always run. LiDAR starts checked, the
    # camera not.
    camera, lidar = tk.BooleanVar(value=False), tk.BooleanVar(value=True)
    key("센서")
    sensor_frame = ttk.Frame(frame)
    sensor_frame.grid(row=row, column=1, sticky="w")
    def sensors_changed():
        controller.request("sensors", camera=camera.get(), lidar=lidar.get())
    sensor_checks = [ttk.Checkbutton(sensor_frame, text=text, variable=variable, command=sensors_changed)
                     for text, variable in (("카메라", camera), ("라이다", lidar))]
    for check in sensor_checks:
        check.pack(side="left", padx=(0, 16))
    sensors_changed()
    def toggle():
        if controller.snapshot()["phase"] in ("stopped", "error"):
            controller.request("start", camera=camera.get(), lidar=lidar.get())
        else:
            controller.request("stop")
    start = ttk.Button(frame, text="시작", style="Primary.TButton", command=toggle)
    start.grid(row=row, column=2, rowspan=2, sticky="ne")
    row += 1
    sensor_note = value(style="Note.TLabel", wraplength=520, justify="left")
    row += 1
    # Who decides the driving, and what that does now (the model, the rules it uses with it).
    driving = tk.StringVar(value=driving_of(controller.assist_choices))
    key("운전")
    driving_frame = ttk.Frame(frame)
    driving_frame.grid(row=row, column=1, sticky="w")
    driving_buttons = [ttk.Radiobutton(driving_frame, text=text, variable=driving, value=name,
                                       command=lambda: controller.request("driving", driving=driving.get()))
                       for name, text in DRIVING_NAMES.items()]
    for button in driving_buttons:
        button.pack(side="left", padx=(0, 16))
    row += 1
    driving_text = value(style="Note.TLabel", wraplength=520, justify="left")
    row += 1
    # The autopilot's target over the road's limit, remembered across runs. The engage mode, the offset's unit
    # and the planner's and drive_speed's switches are set in the choices file (CHOICES).
    choices = controller.assist_choices
    offset_unit = choices.get("offset_unit", "percent")
    offset_value = tk.StringVar(value=f"{choices.get('offset_value', DEFAULT_OFFSET['percent']):g}")
    key("목표 속도")
    offset_frame = ttk.Frame(frame)
    offset_frame.grid(row=row, column=1, sticky="w")
    drive_sent = [clean_offset(offset_unit, offset_value.get())]
    def drive_changed(*_):
        """A value entered: cleaned (the unit's range) and sent when it differs from the last sent."""
        unit, number = clean_offset(offset_unit, offset_value.get())
        if offset_value.get() != f"{number:g}":
            offset_value.set(f"{number:g}")
        if (unit, number) != drive_sent[0]:
            drive_sent[0] = (unit, number)
            controller.request("drive_choices", engage=engage_of(controller.assist_choices), offset_unit=unit, offset_value=number)
    ttk.Label(offset_frame, text="제한속도 +").pack(side="left")
    offset_spin = ttk.Spinbox(offset_frame, from_=0, to=OFFSET_UNITS[offset_unit][1], increment=1, width=5,
                              textvariable=offset_value, command=drive_changed)
    offset_spin.pack(side="left", padx=(2, 4))
    offset_spin.bind("<Return>", drive_changed)
    offset_spin.bind("<FocusOut>", drive_changed)
    ttk.Label(offset_frame, text=OFFSET_UNITS[offset_unit][0]).pack(side="left")
    offset_note = ttk.Label(offset_frame, style="Note.TLabel")
    offset_note.pack(side="left", padx=(10, 0))
    row += 1
    rule()

    # Live status.
    rows = {}
    for name in ("게임", "브리지", "차량", "주행 보조", "", "Foxglove"):
        key(name)
        rows[name] = value(wraplength=540, justify="left")
        row += 1
    rows[""].configure(style="Note.TLabel")
    note_labels = frame.grid_slaves(row=rows[""].grid_info()["row"])
    rule()

    # One recording button: the state topics with the sensors on at its press; the paths sent after a drive.
    key("기록")
    def toggle_record():
        writing = controller.snapshot()["recording"].get("phase") in ("starting", "recording")
        controller.request("record_stop" if writing else "record_start")
    record_button = ttk.Button(frame, text="기록 시작", command=toggle_record)
    record_button.grid(row=row, column=1, sticky="w")
    row += 1
    recording_text = value(wraplength=540, justify="left")
    row += 1
    paths = {}
    def copy(variable, button):
        if variable.get():
            window.clipboard_clear()
            window.clipboard_append(variable.get())
            button.config(text="복사됨")
            window.after(1200, lambda: button.config(text="복사"))
    for name in ("bag 경로", "실행 로그"):
        key(name)
        variable = tk.StringVar()
        entry = ttk.Entry(frame, textvariable=variable, state="readonly", font=("Consolas", 9))
        entry.grid(row=row, column=1, sticky="ew", pady=2)
        # The run folder name is at the end of the path.
        variable.trace_add("write", lambda *_, e=entry: window.after(50, lambda: e.xview_moveto(1)))
        entry.bind("<Configure>", lambda event: event.widget.xview_moveto(1))
        button = ttk.Button(frame, text="복사", width=6)
        button.config(command=lambda v=variable, b=button: copy(v, b))
        button.grid(row=row, column=2, sticky="e", padx=(8, 0), pady=2)
        paths[name] = variable
        row += 1
    rule()

    # Rare settings live in the file; the window only shows what the next start reads.
    key("설정")
    settings_text = value(justify="left", wraplength=520)
    ttk.Button(frame, text="설정 파일 열기", command=lambda: os.startfile(controller.config)).grid(
        row=row, column=2, sticky="ne", padx=(8, 0))
    row += 1
    rule()

    log_frame = ttk.Frame(frame)
    log_frame.grid(row=row, column=0, columnspan=3, sticky="nsew")
    frame.rowconfigure(row, weight=1)
    log = tk.Text(log_frame, height=8, wrap="word", font=("Consolas", 9), state="disabled",
                  relief="solid", borderwidth=1, highlightthickness=0, padx=6, pady=4)
    scroll = ttk.Scrollbar(log_frame, command=log.yview)
    log.config(yscrollcommand=scroll.set)
    scroll.pack(side="right", fill="y")
    log.pack(side="left", fill="both", expand=True)
    row += 1
    ttk.Label(frame, text="창을 닫으면 이 창에서 시작한 프로세스가 모두 종료됩니다.", style="Note.TLabel").grid(
        row=row, column=0, columnspan=3, sticky="w", pady=(6, 0))

    closing = False
    last_logs = None
    shown = {}
    settings_seen = None
    def put(widget, **options):
        """Reconfigure only on change: config calls re-lay out wrapped labels (35% of a core at 4 Hz)."""
        if shown.get(str(widget)) != options:
            widget.config(**options)
            shown[str(widget)] = options
    def close():
        nonlocal closing
        closing = True
        controller.request("close")
    window.protocol("WM_DELETE_WINDOW", close)
    def refresh():
        nonlocal last_logs, settings_seen
        if controller.closed.is_set():
            window.destroy()
            return
        if K.WaitForSingleObject(controller.show, 0) == 0:
            window.deiconify()
            window.lift()
            window.focus_force()
        state = controller.snapshot()
        phase = state["phase"]
        idle = phase in ("stopped", "error")
        relay = state["relay"]
        live = phase == "running" and time.monotonic() - controller.last_relay < 3
        sensors = relay.get("sensors") or {}
        missing = live and sensors.get("available") is False
        put(start, text="시작" if idle else "중지", state="disabled" if closing or phase == "stopping" else "normal")
        for check in sensor_checks:
            put(check, state="disabled" if closing or missing else "normal")
        for button in driving_buttons:
            put(button, state="disabled" if closing or phase == "stopping" else "normal")
        note = driving_note(controller.assist_choices)
        put(driving_text, text=note)
        if bool(note) != bool(driving_text.winfo_manager()):
            driving_text.grid() if note else driving_text.grid_remove()
        offset_on = not closing and phase != "stopping" and engage_of(controller.assist_choices) == "autopilot"
        put(offset_spin, state="normal" if offset_on else "disabled")
        put(offset_note, text="" if engage_of(controller.assist_choices) == "autopilot" else "자율주행에서만 씀")
        wanted, applied = state["sensors"], sensors.get("enabled")
        if missing:
            truck = sensors.get("reason", "").split("current ")[-1].split(";")[0]
            text = f"이 트럭({truck})에는 센서 보정이 없어 카메라·라이다를 쓸 수 없습니다. 설정의 rig를 확인해 주세요."
        elif live and applied is not None and applied != wanted:
            text = "릴레이에 반영하는 중입니다."
        elif wanted["camera"] or wanted["lidar"]:
            text = ("Foxglove 패널, 점유 노드(라이다), 기록이 구독할 때만 게임에서 렌더링합니다. 켠 센서는 기록에 함께 남습니다." +
                    (" 라이다는 미러 뷰의 depth로 만들어 카메라를 꺼도 그 뷰는 렌더링합니다." if wanted["lidar"] and not wanted["camera"] else ""))
        else:
            text = "꺼 두면 구독이 있어도 렌더링하지 않습니다. 실행 중에 바꾸면 바로 적용됩니다."
        put(sensor_note, text=text)
        put(rows["게임"], text=state["game"])
        bridge = state["message"]
        if phase == "running":
            commands = relay.get("drive_commands") or {}
            bridge += f" · 명령 {commands.get('forwarded_commands', 0):,}개 전달, 지연 폐기 {commands.get('stale_commands', 0)}"
            if relay.get("capture_active") or relay.get("sent_bundles"):
                bridge += (f"\n센서 수집 {'활성' if relay.get('capture_active') else '대기'} · {relay.get('sent_bundles', 0):,} 묶음"
                           f" · 큐 누락 {relay.get('queue_dropped', 0)} · 50 ms 넘은 발행 {(relay.get('slow_publishes') or {}).get('count', 0)}")
        put(rows["브리지"], text=bridge, style="Error.TLabel" if phase == "error" else "TLabel")
        put(rows["차량"], text=vehicle_status(state.get("vehicle"), state.get("mass")) if not idle else "꺼짐")
        assist = state["assist"]
        mask, reason = observed_drive(relay, time.monotonic() - controller.last_relay)
        if assist == "standby":
            text = assist_status(engage_of(controller.assist_choices), mask, reason, state.get("destination"), controller.drive_restart)
        elif assist.startswith("exited"):
            text = f"대기 종료됨 (code={assist.split(':')[1]}) · 중지 후 다시 시작해 주세요."
        elif assist == "missing":
            text = "지도 provider가 빌드되지 않아 꺼 두었습니다 · 로그 칸의 빌드 명령을 실행한 뒤 중지 후 다시 시작해 주세요."
        else:
            text = ("브리지가 연결되면 " + ("자율주행 대기를" if engage_of(controller.assist_choices) == "autopilot" else "크루즈 버튼 대기를")
                    + " 켭니다.") if not idle else "꺼짐"
        put(rows["주행 보조"], text=text, style="Error.TLabel" if assist.startswith("exited") or assist == "missing" else
            "Strong.TLabel" if assist == "standby" else "TLabel")
        note = state["assist_note"]
        put(rows[""], text=note)
        for label in note_labels:  # No empty line under the assist state.
            if bool(note) != bool(label.winfo_manager()):
                label.grid() if note else label.grid_remove()
        put(rows["Foxglove"], text=f"ws://127.0.0.1:{FOXGLOVE_PORT} · " + ("접속 대기" if state.get("foxglove") else
                                    "시작 중" if not idle else "꺼짐"))
        recording = state["recording"]
        record_phase = recording.get("phase", "idle")
        writing = record_phase in ("starting", "recording", "stopping")
        usable = not closing and record_phase != "stopping" and (writing or phase == "running")
        put(record_button, text="기록 종료" if writing else "기록 시작", state="normal" if usable else "disabled")
        labels = {"idle": "기록 안 함", "starting": "기록 준비", "recording": "기록 중", "stopping": "파일 마무리 중",
                  "saved": "저장 완료", "error": "기록 오류"}
        record_label = labels.get(record_phase, record_phase)
        if recording.get("path"):
            record_label += {"state": " · 차량 상태", "sensors": " · 센서 포함"}.get(recording.get("profile"), "")
            record_label += f" · {recording.get('bytes', 0) / 1024**2:.1f} MiB"
            if record_phase in ("saved", "error"):
                record_label += f" · {recording.get('message_count', 0):,}개 메시지"
        error = state.get("recording_error") or recording.get("error")
        if error:
            record_label += "\n" + (error if len(error) < 300 else error[:300] + " … recorder.log 참고")
        put(recording_text, text=record_label, style="Error.TLabel" if error else "TLabel")
        if paths["bag 경로"].get() != recording.get("path", ""):
            paths["bag 경로"].set(recording.get("path", ""))
        if paths["실행 로그"].get() != state["log_dir"]:
            paths["실행 로그"].set(state["log_dir"])
        try:
            stamp = controller.config.stat().st_mtime
        except OSError:
            stamp = None
        if stamp != settings_seen:
            settings_seen = stamp
            put(settings_text, text=settings_summary(controller.config))
        text = "\n".join(state["logs"])
        if text != last_logs:
            log.config(state="normal")
            log.delete("1.0", "end")
            log.insert("end", text)
            log.see("end")
            log.config(state="disabled")
            last_logs = text
        window.after(250, refresh)
    refresh()
    window.mainloop()


def main():
    try:
        controller = Controller()
    except FileExistsError:
        return
    try:
        show_window(controller)
    finally:
        controller.close()


if __name__ == "__main__":
    main()
