"""One launcher-owned rosbag2 recorder, with observed process and file status."""
from datetime import datetime
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid

import yaml


# Display-only topics are not recorded: /ets2/hud/markers (the HUD's MarkerArray, 41-45 KB at
# 30 Hz, 67-71% of the bytes of both drives of 2026-12-01) is drawn from topics recorded here
# (assist, plan, mpc_plan, lane, GT traffic and poses), and /ets2/overlay/path and
# /ets2/overlay/style are the relay's older HUD inputs, which no node of a drive publishes.
STATE_TOPICS = [
    "/clock", "/tf", "/tf_static", "/ets2/vehicle/state", "/ets2/vehicle/actuation", "/ets2/vehicle/powertrain", "/ets2/drive/state", "/ets2/drive/command",
    "/ets2/ground_truth/ego/pose", "/ets2/imu/data_raw", "/ets2/wheels/state",
    "/ets2/wheels/odometry", "/ets2/gnss/fix", "/ets2/sensors/config", "/diagnostics",
    "/ets2/drive/assist", "/ets2/drive/lane", "/ets2/drive/plan", "/ets2/drive/mpc_plan",
    "/ets2/ground_truth/traffic", "/ets2/ground_truth/semaphores", "/ets2/planning/behavior", "/ets2/planning/turn_signal", "/ets2/planning/stop", "/ets2/planning/policy",
    # The planner's manual toll booth presses (a counter; drive_speed's go out in /ets2/drive/command).
    "/ets2/planning/activate",
    "/ets2/ground_truth/trailer/pose",
    # SDK gameplay events (fines, tolls, ferries, jobs) as JSON lines: core 0.67.0 with loader 0.49.0.
    "/ets2/game/events",
]
# MCAP chunks compressed with zstd at its fastest level (rosbag2's MCAP storage preset; the
# chunks were uncompressed before). Foxglove and the mcap Python reader (apps/learn/bag_traffic.py,
# with zstandard) read such chunks as they are, unlike rosbag2's own file or message compression.
# The first drive of 2026-12-01 rewritten so (ros2 bag convert): 115.5 MB a minute before,
# 7.5 MB after (the remaining topics compress 5.1 to 1).
STORAGE_PRESET = "zstd_fast"
# rosbag2 closes its MCAP (metadata.yaml, index) only on CTRL_C; CTRL_BREAK and
# termination leave the file unfinished (docs/22 §6). CTRL_C reaches a process
# only through its console, so the recorder gets its own hidden console and a
# helper attaches to it to send the event.
_CTRL_C = ("import ctypes,sys;k=ctypes.WinDLL('kernel32');k.FreeConsole();"
           "k.AttachConsole(int(sys.argv[1])) or sys.exit(1);k.SetConsoleCtrlHandler(None,True);"
           "sys.exit(0 if k.GenerateConsoleCtrlEvent(0,0) else 1)")


def _hidden_console():
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = 0  # SW_HIDE
    return startup


def record_command(path, profile, topics):
    """The recorder's command line: MCAP with zstd chunks into path, the profile's cache."""
    return ["ros2", "bag", "record", "-s", "mcap", "--storage-preset-profile", STORAGE_PRESET, "-o", str(path),
            "--disable-keyboard-controls", "--node-name", "ets2_drive_recorder",
            "--max-cache-size", str(8 * 1024**2 if profile == "state" else 32 * 1024**2),
            "--topics", *topics]


class BagRecording:
    def __init__(self, config, job=None):
        self.config = Path(config)
        self.job = job
        self.process = None
        self.directory = None
        self.stop_at = None
        self.status = {"phase": "idle"}

    def start(self, profile, sensors=None):
        if self.process is not None:
            return  # A repeated start never creates a second recorder.
        if profile not in ("state", "sensors"):
            raise ValueError("Unknown recording profile")
        settings = json.loads(self.config.read_text(encoding="utf-8"))
        selected = settings.get("sensor_recording_root" if profile == "sensors" else "recording_root")
        if profile == "sensors" and not selected:
            raise ValueError("센서 포함 기록은 설정의 sensor_recording_root에 저장 폴더를 지정해 주세요.")
        if selected:
            root = Path(selected).expanduser().resolve()
            if not root.is_dir():
                raise FileNotFoundError("기록 저장 폴더를 찾을 수 없습니다: " + str(root))
        else:
            root = self.config.parent.parent / "recordings"
            root.mkdir(exist_ok=True)
        free = shutil.disk_usage(root).free
        # Leave room for the recorder's buffers and final MCAP indexes on stop.
        if free < 1024**3:
            raise OSError("기록 저장 공간이 1 GiB 미만입니다: " + str(root))
        topics = list(STATE_TOPICS)
        # The sensors enabled at the start (all without a choice, as before).
        sensors = sensors or {"camera": True, "lidar": True}
        if profile == "sensors" and sensors.get("camera"):
            topics += ["/ets2/frame_info", "/ets2/frame_info/exposure"]
            for camera in ("C_FN", "C_FW", "C_RL", "C_RR"):
                topics += [f"/ets2/camera/{camera}/preview/image/compressed",
                           f"/ets2/camera/{camera}/preview/camera_info",
                           f"/ets2/ground_truth/{camera}/objects"]
        if profile == "sensors" and sensors.get("lidar"):
            topics += [f"/ets2/lidar/{name}/points" for name in ("L_F", "L_PL", "L_PR")]
        self.directory = root / (datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:8])
        self.directory.mkdir()
        self.stop_at = None
        self.status = {"phase": "starting", "profile": profile, "path": str(self.directory / "bag"),
                       "bytes": 0, "free_bytes": free, "message_count": 0}
        command = record_command(self.status["path"], profile, topics)
        try:
            with (self.directory / "recorder.log").open("w") as log:
                # In the launcher's job before it runs (Job.popen): ros2.exe starts python at once.
                start = self.job.popen if self.job else subprocess.Popen
                self.process = start(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                     creationflags=subprocess.CREATE_NEW_CONSOLE, startupinfo=_hidden_console())
        except OSError:
            self.status["phase"] = "error"
            raise
        self.status.update(phase="recording", pid=self.process.pid)

    def stop(self):
        if self.process is None or self.stop_at is not None:
            return
        self.stop_at = time.monotonic()
        self.status["phase"] = "stopping"
        if self.process.poll() is None:
            subprocess.run([sys.executable, "-c", _CTRL_C, str(self.process.pid)],
                           creationflags=subprocess.CREATE_NO_WINDOW, timeout=10)

    def poll(self):
        try:
            if self.directory:
                self.status["bytes"] = sum(p.stat().st_size for p in self.directory.glob("bag/*.mcap"))
                self.status["free_bytes"] = shutil.disk_usage(self.directory).free
        except OSError as error:
            self.status["error"] = "기록 저장 장치 오류: " + str(error)
            self.stop()
        if self.process is None:
            return dict(self.status)
        if self.status["free_bytes"] < 1024**3:
            self.status["error"] = "남은 공간이 1 GiB 미만이어서 기록을 종료했습니다."
            self.stop()
        code = self.process.poll()
        if code is None:
            if self.stop_at is not None and time.monotonic() - self.stop_at > 8:
                self.process.kill()
                self.process.wait(timeout=2)
                self.status["error"] = "기록기 정상 종료 시간 초과. bag 복구가 필요할 수 있습니다."
                return self.poll()
            return dict(self.status)
        expected_stop = self.stop_at is not None
        self.process.wait()
        self.process = None
        metadata = self.directory / "bag" / "metadata.yaml"
        try:
            if metadata.is_file():
                info = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]
                self.status["message_count"] = info["message_count"]
                self.status["topics"] = {t["topic_metadata"]["name"]: t["message_count"]
                                         for t in info["topics_with_message_count"]}
            else:
                self.status["error"] = "기록 종료 정보가 없습니다. recorder.log를 확인해 주세요."
        except (OSError, ValueError, KeyError, yaml.YAMLError) as error:
            self.status["error"] = "기록 결과를 읽지 못했습니다: " + str(error)
        if code != 0 or not expected_stop:
            try:
                log = (self.directory / "recorder.log").read_text(errors="replace")[-2000:]
            except OSError:
                log = "기록 로그를 읽을 수 없습니다."
            self.status["error"] = f"기록기가 종료됐습니다 (code={code}): {log}"
        self.status["phase"] = "error" if self.status.get("error") else "saved"
        self.status.pop("pid", None)
        return dict(self.status)

    def close(self):
        self.stop()
        while self.process is not None:
            self.poll()
            if self.process is not None:
                time.sleep(.1)
