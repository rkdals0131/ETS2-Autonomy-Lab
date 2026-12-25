"""Launcher decisions without the game or ROS: the relay report timeout after a restart, a
missing map provider that only turns the assistance off, and the Job Object holding a child and
the child it starts at once (Python child processes, no ROS).

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 구성요소 시험  [launcher](../../apps/launcher/launcher.py)
"""
from collections import deque
import ctypes as C
from ctypes import wintypes as W
import json
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import launcher  # noqa: E402


def bare_controller():
    """A Controller without its worker, mutex or children."""
    c = launcher.Controller.__new__(launcher.Controller)
    c.lock, c.logs, c.session_log = threading.Lock(), deque(maxlen=80), None
    c.state = {"relay": {}, "assist": "off"}
    c.relay_stop = c.relay = None
    c.config = Path("bridge.local.json")
    c.sensors = {"camera": False, "lidar": False}
    c.spawned = []
    c.spawn = lambda command, source, extra_flags=0: c.spawned.append((source, command)) or object()
    return c


class RelayWaitTest(unittest.TestCase):
    def test_decision(self):
        """릴레이 상태에 따른 실행 여부 판단"""
        self.assertEqual(launcher.relay_wait(10.0, 9.0, {"sent_bundles": 0}, 0.0), "running")
        self.assertEqual(launcher.relay_wait(10.0, 9.0, {}, 0.0), "connecting")  # no report yet
        self.assertEqual(launcher.relay_wait(40.0, 30.0, {"sent_bundles": 0}, 0.0), "timeout")
        self.assertEqual(launcher.relay_wait(40.0, 30.0, {"sent_bundles": 0}, 10.0), "connecting")

    def test_waiting_for_a_truck_does_not_time_out(self):
        """트럭 로드를 기다리는 동안 시작 제한 시간을 새로 셈"""
        c = bare_controller()
        c._spawn_relay()
        try:
            c.relay = SimpleNamespace(pid=7, poll=lambda: None)
            c.lines = queue.Queue()
            c.foxglove = c.follow = c.drive = c.sensor_change = c.hud = c.planner = c.occupancy = None
            c.map_files = c.yard_export = None
            c.param_pids, c.desired, c.planner_path, c.recording = {}, False, None, None
            c._restart_drive_if_released = lambda: None
            c._apply_sensors = c._send_parameters = lambda now: None
            c.log = lambda *a, **k: None
            c.started = time.monotonic() - 100
            c.lines.put(("relay", 7, '{"waiting":"truck"}'))
            c._observe()
            now = time.monotonic()
            self.assertEqual(launcher.relay_wait(now + 4, c.last_relay, c.state["relay"], c.started), "connecting")
        finally:
            c.relay_stop.close()

    def test_restart_gets_a_fresh_timeout(self):
        """재시작 시 새 대기 시간 부여"""
        c = bare_controller()
        c.started, c.last_relay = 0.0, 100.0  # the first relay started long ago and reported
        c.state["relay"] = {"sent_bundles": 5, "paused": False}
        c._spawn_relay()  # exit code 3: the launcher starts a new relay
        try:
            self.assertEqual(c.state["relay"], {})  # the old relay's report is gone
            now = c.last_relay + 3.5  # the new relay has not reported for 3.5 s
            self.assertEqual(launcher.relay_wait(now, c.last_relay, c.state["relay"], c.started), "connecting")
            # Before the fix: the stale report counted for 3 s, then the first start time ended it all.
            self.assertEqual(launcher.relay_wait(now, c.last_relay, {"sent_bundles": 5}, 0.0), "timeout")
        finally:
            c.relay_stop.close()


# The cadences the launcher adds where bridge.local.json has none (the user's choices, 2026-12-08).
CADENCES = {"lidar_range_hz": 5.0, "lidar_range_still_hz": 0.5, "preview_hz": 2.0, "preview_still_hz": 0.2}


class RelayConfigTest(unittest.TestCase):
    """The cadences the relay is started with: the LiDAR range image 5 Hz moving, 0.5 Hz still, and the camera
    previews 2 Hz moving, 0.2 Hz still, each unless bridge.local.json sets its own."""
    def test_values(self):
        """센서 활성화 조합을 릴레이 설정에 반영"""
        self.assertEqual(launcher.relay_settings({}), CADENCES)
        own = {"rig": "r.json", "lidar_range_hz": 2.0}
        self.assertEqual(launcher.relay_settings(own), {**CADENCES, **own})
        # bridge.local.json's preview_hz wins; the standing rate is still added.
        self.assertEqual(launcher.relay_settings({"preview_hz": 10.0}), {**CADENCES, "preview_hz": 10.0})
        both = {"preview_hz": 4.0, "preview_still_hz": 4.0}
        self.assertEqual(launcher.relay_settings(both), {**CADENCES, **both})

    def test_file_beside_the_settings_and_the_relays_command_line(self):
        """설정 파일 옆에 생성한 릴레이 구성의 경로 전달"""
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "bridge.local.json"
            settings = {"rig": "../../ot/presets/rig.json", "lidar": "../../ot/presets/lidar.json", "camera_hz": 30.0}
            config.write_text(json.dumps(settings), encoding="utf-8")
            c = bare_controller()
            c.config = config
            c._spawn_relay()
            try:
                command = c.spawned[0][1]
            finally:
                c.relay_stop.close()
            written = Path(directory) / "relay.local.json"
            self.assertEqual(command[1], str(written))
            self.assertEqual(json.loads(written.read_text(encoding="utf-8")),
                             {**CADENCES, **settings})
            self.assertEqual(json.loads(config.read_text(encoding="utf-8")), settings)   # untouched
            self.assertIn("camera_enabled:=false", command)

    def test_unreadable_settings_go_to_the_relay_as_they_are(self):
        """설정을 읽을 수 없을 때 원본 경로 유지"""
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "bridge.local.json"
            self.assertEqual(launcher.write_relay_config(missing), missing)
            missing.write_text("{half", encoding="utf-8")
            self.assertEqual(launcher.write_relay_config(missing), missing)
            self.assertFalse((Path(directory) / "relay.local.json").exists())


class MissingProviderTest(unittest.TestCase):
    def test_assistance_off_relay_untouched(self):
        """운전 보조를 꺼도 릴레이 유지"""
        c = bare_controller()
        saved = launcher.PROJECT_ROOT, launcher.BRIDGE_ROOT
        with tempfile.TemporaryDirectory() as empty:
            launcher.PROJECT_ROOT = launcher.BRIDGE_ROOT = Path(empty)
            try:
                c._drive_cruise()  # used to raise and stop the relay and Foxglove
            finally:
                launcher.PROJECT_ROOT, launcher.BRIDGE_ROOT = saved
        self.assertEqual(c.state["assist"], "missing")
        self.assertEqual(c.spawned, [])
        self.assertTrue(any("map_lane_provider.csproj" in line for line in c.logs), list(c.logs))


# The child starts its grandchild as its first statement and prints its pid.
STARTS_A_CHILD = ("import subprocess, sys, time; "
                  "g = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)']); "
                  "print(g.pid, flush=True); time.sleep(30)")


def job_pids(job):
    class List(C.Structure):
        _fields_ = [("assigned", W.DWORD), ("listed", W.DWORD), ("pids", C.c_size_t * 16)]
    ids = List()
    query = C.WinDLL("kernel32", use_last_error=True).QueryInformationJobObject
    query.restype, query.argtypes = W.BOOL, [W.HANDLE, C.c_int, C.c_void_p, W.DWORD, C.c_void_p]
    if not query(job.handle, 3, C.byref(ids), C.sizeof(ids), None):  # JobObjectBasicProcessIdList
        raise C.WinError(C.get_last_error())
    return set(ids.pids[:ids.listed])


class JobTest(unittest.TestCase):
    def test_child_runs_in_the_job_with_its_child(self):
        """런처가 시작한 자식과 손자 프로세스의 종료 범위 확인"""
        job = launcher.Job()
        try:
            child = job.popen([sys.executable, "-c", STARTS_A_CHILD], stdin=subprocess.DEVNULL,
                              stdout=subprocess.PIPE, text=True, creationflags=subprocess.CREATE_NO_WINDOW)
            with child.stdout:
                grandchild = int(child.stdout.readline())  # it was resumed and ran
            self.assertLessEqual({child.pid, grandchild}, job_pids(job))
            waiter = launcher.K.OpenProcess(0x100000, False, grandchild)  # SYNCHRONIZE
            self.assertTrue(waiter)
        finally:
            job.close()  # KILL_ON_JOB_CLOSE: both end here
        try:
            child.wait(timeout=10)
            self.assertEqual(launcher.K.WaitForSingleObject(waiter, 10000), 0)
        finally:
            launcher.K.CloseHandle(waiter)


if __name__ == "__main__":
    unittest.main()
