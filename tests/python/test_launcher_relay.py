"""Launcher decisions without the game or ROS: the relay report timeout after a restart, a
missing map provider that only turns the assistance off, and the Job Object holding a child and
the child it starts at once (Python child processes, no ROS).

Run: py -3 -m unittest discover -s tests/python -v
"""
from collections import deque
import ctypes as C
from ctypes import wintypes as W
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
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
        self.assertEqual(launcher.relay_wait(10.0, 9.0, {"sent_bundles": 0}, 0.0), "running")
        self.assertEqual(launcher.relay_wait(10.0, 9.0, {}, 0.0), "connecting")  # no report yet
        self.assertEqual(launcher.relay_wait(40.0, 30.0, {"sent_bundles": 0}, 0.0), "timeout")
        self.assertEqual(launcher.relay_wait(40.0, 30.0, {"sent_bundles": 0}, 10.0), "connecting")

    def test_restart_gets_a_fresh_timeout(self):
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


class MissingProviderTest(unittest.TestCase):
    def test_assistance_off_relay_untouched(self):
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
