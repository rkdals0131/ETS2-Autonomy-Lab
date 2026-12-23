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

from ros_transport import ros_environment


# Display-only topics are not recorded: /ets2/hud/markers (the HUD's MarkerArray, 41-45 KB at
# 30 Hz, 67-71% of the bytes of both drives of 2026-12-01) and /ets2/hud/road (its road/* markers
# alone) are drawn from topics recorded here (assist, plan, mpc_plan, lane, GT traffic and poses),
# and /ets2/overlay/path and
# /ets2/overlay/style are the relay's older HUD inputs, which no node of a drive publishes.
# The state profile's topics in groups; STATE_TOPICS below is all of them in this order. A new topic
# goes into its group (or a new group added to STATE_TOPICS).
RELAY_TOPICS = [
    "/clock", "/tf", "/tf_static", "/ets2/vehicle/state", "/ets2/vehicle/actuation", "/ets2/vehicle/powertrain", "/ets2/drive/state",
    "/ets2/ground_truth/ego/pose", "/ets2/imu/data_raw", "/ets2/wheels/state",
    "/ets2/wheels/odometry", "/ets2/gnss/fix", "/ets2/sensors/config", "/diagnostics",
    "/ets2/ground_truth/traffic", "/ets2/ground_truth/semaphores",
    "/ets2/ground_truth/trailer/pose",
    # SDK gameplay events (fines, tolls, ferries, jobs) as JSON lines: core 0.67.0 with loader 0.49.0.
    "/ets2/game/events",
]
# The relay's further game state (ets2_msgs 0.7.0 with loader 0.50.0): the job (JobInfo, latched), the
# truck's configuration (VehicleConfiguration, latched), the trailers' coupling and attitude (TrailerState,
# every SDK frame, 236 B with one trailer) and the truck's status (VehicleStatus: wear, lights, game time,
# distance and time left; 10-13 Hz, 180 B). Estimated about 50 MB an hour for the trailers and 7 MB for
# the status before compression. The job's parking spots and the job trailer from the game's memory
# (JobTarget, ets2_msgs 0.9.0 with core 0.70.0 at Tier 1; latched, published on change: 2 Hz at most while
# the trailer moves). Further relay topics go here.
RELAY_EXTRA_TOPICS = ["/ets2/game/job", "/ets2/vehicle/configuration", "/ets2/vehicle/trailers", "/ets2/vehicle/status",
                      "/ets2/game/job_target", "/ets2/vehicle/boxes"]
DRIVE_TOPICS = [
    "/ets2/drive/command", "/ets2/drive/assist", "/ets2/drive/lane", "/ets2/drive/plan", "/ets2/drive/mpc_plan",
    "/ets2/drive/junction_wait",
]
PLANNER_TOPICS = [
    "/ets2/planning/behavior", "/ets2/planning/turn_signal", "/ets2/planning/stop", "/ets2/planning/policy",
    # The planner's manual toll booth presses (a counter; drive_speed's go out in /ets2/drive/command).
    "/ets2/planning/activate",
    # drive_speed's yard mode (S43): the plan it drives (C5 Trajectory, latched; empty when cancelled) and the
    # yard session's status (JSON, latched: 10 Hz while a task is under way, also in the standby).
    "/ets2/planning/yard_path", "/ets2/planning/yard_status",
    # The road MPPI's answers with their solve times (JSON, 10 Hz with the launcher's MPPI switch on).
    "/ets2/planning/mppi",
]
# Why the stack did what it did (P1-10), JSON in std_msgs/String: drive_speed's every 50 ms in a session
# (the speed caps and the one that won, the steering, the lane against the provider's files, the stop
# point; control/drive_debug.hpp) and the planner's every tick (each stop kind and the one in force, the
# lights, the vehicles the junction yield timed; planning/planner_debug.hpp). Measured without the game
# (2026-12-01, the third drive's city part played back): drive_speed's about 870 B a record, 1.0 MB a
# minute raw and 0.17 MB in the zstd chunks while armed (2 Hz in the standby); the planner's about 1.7 KB a
# tick, 1.0 MB a minute raw and 0.08 MB in the zstd chunks.
DEBUG_TOPICS = ["/ets2/drive/debug", "/ets2/planning/debug"]
# The map provider's files whole at every version (ets2_autonomy map_files, latched: a recording started
# later has the versions in force at its start): the followed lane file and the lanes beside it, the
# game route and the scene. The third drive's poses through the provider again (16.4 min): 1.93 MB a
# minute raw, 97% of it the scene (32 versions a minute, 57 KB each), 0.17 MB in the zstd chunks.
MAP_TOPICS = ["/ets2/map/lane_file/main", "/ets2/map/lane_file/left", "/ets2/map/lane_file/right",
              "/ets2/map/route", "/ets2/map/scene"]
# The occupancy node's grid, its near grid (the cells the planner's MPPI near cost reads) and the distance
# to the first unexplained obstacle on the path; the node publishes them only while it receives LiDAR
# range images, the near grid only while it has a subscriber.
PERCEPTION_TOPICS = ["/ets2/perception/occupancy", "/ets2/perception/occupancy_near", "/ets2/perception/blocked_m"]
STATE_TOPICS = RELAY_TOPICS + RELAY_EXTRA_TOPICS + DRIVE_TOPICS + PLANNER_TOPICS + DEBUG_TOPICS + MAP_TOPICS + PERCEPTION_TOPICS
LIDARS = ("L_F", "L_PL", "L_PR")
# The sensors profile records each LiDAR as its range image and its latched beam directions
# (apps/learn/bev/lidar_range.py rebuilds the points); the full point clouds as well only with this
# setting true in the launcher's settings file.
LIDAR_POINTS_SETTING = "sensor_recording_lidar_points"


def lidar_topics(points=False):
    """The recorded topics of the three LiDARs."""
    topics = [f"/ets2/lidar/{name}/{kind}" for name in LIDARS for kind in ("range/compressed", "beams")]
    return topics + ([f"/ets2/lidar/{name}/points" for name in LIDARS] if points else [])


def recording_profile(sensors):
    """The profile of the one recording button: sensors while a rendered sensor is on, else state."""
    return "sensors" if sensors and (sensors.get("camera") or sensors.get("lidar")) else "state"
# MCAP chunks compressed with zstd (mcap_storage.yaml). Foxglove and the mcap Python reader
# (apps/learn/bag_traffic.py, with zstandard) read such chunks as they are, unlike rosbag2's own file
# or message compression.
STORAGE_CONFIG = Path(__file__).resolve().parent / "mcap_storage.yaml"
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
    return ["ros2", "bag", "record", "-s", "mcap", "--storage-config-file", str(STORAGE_CONFIG), "-o", str(path),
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
        # The sensors enabled at the start (all of them without a choice).
        sensors = sensors or {"camera": True, "lidar": True}
        selected = (profile == "sensors" and settings.get("sensor_recording_root")) or settings.get("recording_root")
        if profile == "sensors" and sensors.get("camera") and not settings.get("sensor_recording_root"):
            raise ValueError("카메라를 켠 기록은 설정의 sensor_recording_root에 저장 폴더를 지정해 주세요.")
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
        if profile == "sensors" and sensors.get("camera"):
            topics += ["/ets2/frame_info", "/ets2/frame_info/exposure"]
            for camera in ("C_FN", "C_FW", "C_RL", "C_RR"):
                topics += [f"/ets2/camera/{camera}/preview/image/compressed",
                           f"/ets2/camera/{camera}/preview/camera_info",
                           f"/ets2/ground_truth/{camera}/objects"]
        if profile == "sensors" and sensors.get("lidar"):
            topics += lidar_topics(settings.get(LIDAR_POINTS_SETTING) is True)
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
                self.process = start(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log, env=ros_environment(),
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
