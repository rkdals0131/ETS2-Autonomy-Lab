"""otpy.StateReader holds Local\\OT_State_Reader: a second reader is refused with the rule,
share=True skips the lock, and a reader that fails to open leaves the lock free. Works
without the game (opening the mapping then fails after the lock).

Run: py -3 -m unittest discover -s tests/python -v
"""
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ot" / "py"))
from otpy import client  # noqa: E402

HOLD = r"""
import ctypes, sys, time
k = ctypes.WinDLL("kernel32")
k.CreateMutexW.restype = ctypes.c_void_p
h = ctypes.c_void_p(k.CreateMutexW(None, False, "Local\\OT_State_Reader"))
print(k.WaitForSingleObject(h, 0), flush=True)
sys.stdin.readline()
"""
TRY = r"""
import ctypes
k = ctypes.WinDLL("kernel32")
k.CreateMutexW.restype = ctypes.c_void_p
h = ctypes.c_void_p(k.CreateMutexW(None, False, "Local\\OT_State_Reader"))
print(k.WaitForSingleObject(h, 0))
"""


class ReaderLockTest(unittest.TestCase):
    def test_second_reader_refused(self):
        holder = subprocess.Popen([sys.executable, "-c", HOLD], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        try:
            self.assertEqual(holder.stdout.readline().strip(), "0")  # the other "reader" holds it
            with self.assertRaises(RuntimeError) as refused:
                client.StateReader()
            self.assertIn("one reader at a time", str(refused.exception))
            self.assertIn("--share-state", str(refused.exception))
            with self.assertRaises(Exception) as shared:
                client.StateReader(share=True)  # past the lock; without the game the mapping is absent
            self.assertNotIsInstance(shared.exception, RuntimeError)
        finally:
            holder.communicate("\n")

    def test_failed_open_releases_the_lock(self):
        with self.assertRaises(OSError):
            client.StateReader()  # takes the lock, then finds no game mapping
        free = subprocess.run([sys.executable, "-c", TRY], capture_output=True, text=True, check=True)
        self.assertEqual(free.stdout.strip(), "0")


if __name__ == "__main__":
    unittest.main()
