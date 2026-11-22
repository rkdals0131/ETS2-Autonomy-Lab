"""otpy.StateReader holds Local\\OT_State_Reader: a second reader is refused with the rule,
share=True skips the lock, and a reader that fails to open leaves the lock free.

The tests use a lock and a mapping name of their own (per process), so a running relay,
another reader or the game on this PC neither holds their lock nor gives them a mapping
(2026-11-22: with the relay running, the real lock name failed both tests). Opening the
mapping therefore always fails after the lock.

Run: py -3 -m unittest discover -s tests/python -v
"""
import inspect
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ot" / "py"))
from otpy import client  # noqa: E402

LOCK = rf"Local\OT_State_Reader_test_{os.getpid()}"
MAPPING = rf"Local\OT_State_test_{os.getpid()}"  # never created: no game maps this name
HOLD = r"""
import ctypes, sys, time
k = ctypes.WinDLL("kernel32")
k.CreateMutexW.restype = ctypes.c_void_p
h = ctypes.c_void_p(k.CreateMutexW(None, False, sys.argv[1]))
print(k.WaitForSingleObject(h, 0), flush=True)
sys.stdin.readline()
"""
TRY = r"""
import ctypes, sys
k = ctypes.WinDLL("kernel32")
k.CreateMutexW.restype = ctypes.c_void_p
h = ctypes.c_void_p(k.CreateMutexW(None, False, sys.argv[1]))
print(k.WaitForSingleObject(h, 0))
"""


def reader(**options):
    return client.StateReader(lock_name=LOCK, mapping_name=MAPPING, **options)


class ReaderLockTest(unittest.TestCase):
    def test_defaults_are_the_live_names(self):
        # Only the tests pass other names; every other caller gets the relay's lock and the game's mapping.
        defaults = inspect.signature(client.StateReader).parameters
        self.assertEqual(defaults["lock_name"].default, r"Local\OT_State_Reader")
        self.assertEqual(defaults["mapping_name"].default, r"Local\OT_State")

    def test_second_reader_refused(self):
        holder = subprocess.Popen([sys.executable, "-c", HOLD, LOCK], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        try:
            self.assertEqual(holder.stdout.readline().strip(), "0")  # the other "reader" holds it
            with self.assertRaises(RuntimeError) as refused:
                reader()
            message = str(refused.exception)
            self.assertIn("one reader at a time", message)
            self.assertIn(LOCK, message)
            self.assertIn("stop the other reader", message)
            self.assertIn("share=True", message)
            self.assertIn("ot.cmd watch does not", message)  # watch has no --share-state
            with self.assertRaises(Exception) as shared:
                reader(share=True)  # past the lock; the mapping is absent
            self.assertNotIsInstance(shared.exception, RuntimeError)
        finally:
            holder.communicate("\n")

    def test_failed_open_releases_the_lock(self):
        with self.assertRaises(OSError):
            reader()  # takes the lock, then finds no mapping
        free = subprocess.run([sys.executable, "-c", TRY, LOCK], capture_output=True, text=True, check=True)
        self.assertEqual(free.stdout.strip(), "0")


if __name__ == "__main__":
    unittest.main()
