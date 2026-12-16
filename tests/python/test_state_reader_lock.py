"""otpy.StateReader holds Local\\OT_State_Reader: a second reader is refused with the rule,
share=True skips the lock, and a reader that fails to open leaves the lock free.

The tests use a lock and a mapping name of their own (per process), so a running relay,
another reader or the game on this PC neither holds their lock nor gives them a mapping
(2026-11-22: with the relay running, the real lock name failed both tests). Opening the
mapping therefore always fails after the lock.

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 통합 시험  [client](../../ot/py/otpy/client.py)
"""
import ctypes
import inspect
import os
import struct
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
        """게임과 릴레이에서 쓰는 기본 잠금 및 공유 메모리 이름 확인"""
        defaults = inspect.signature(client.StateReader).parameters
        self.assertEqual(defaults["lock_name"].default, r"Local\OT_State_Reader")
        self.assertEqual(defaults["mapping_name"].default, r"Local\OT_State")

    def test_second_reader_refused(self):
        """동일한 상태 자료를 읽는 두 번째 프로세스 거부"""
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
        """상태 자료 열기 실패 후 잠금 해제"""
        with self.assertRaises(OSError):
            reader()  # takes the lock, then finds no mapping
        free = subprocess.run([sys.executable, "-c", TRY, LOCK], capture_output=True, text=True, check=True)
        self.assertEqual(free.stdout.strip(), "0")


class StateAbiTest(unittest.TestCase):
    """A ring of the other OT_State ABI (64 KiB slots, core 0.64.1 and older) is refused by name, before
    its slots are mapped; the matching header passes the check."""

    def test_header_check(self):
        """공유 메모리 헤더 형식 불일치 거부"""
        client.check_state_abi(b"OTSTATE1", 2, 8, 262144)
        with self.assertRaises(ValueError) as old:
            client.check_state_abi(b"OTSTATE1", 1, 8, 65536)
        self.assertIn("ABI 1", str(old.exception))
        self.assertIn("core 0.65.0", str(old.exception))
        with self.assertRaises(ValueError):
            client.check_state_abi(b"OTBNDL01", 2, 8, 262144)

    def test_old_ring_refused(self):
        """이전 ABI로 작성된 원형 버퍼 거부"""
        k = ctypes.WinDLL("kernel32", use_last_error=True)
        k.CreateFileMappingW.restype = ctypes.c_void_p
        k.CreateFileMappingW.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_wchar_p]
        k.MapViewOfFile.restype = ctypes.c_void_p
        k.MapViewOfFile.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_size_t]
        k.UnmapViewOfFile.argtypes = [ctypes.c_void_p]
        k.CloseHandle.argtypes = [ctypes.c_void_p]
        name = rf"Local\OT_State_abi_test_{os.getpid()}"
        size = 64 + 8 * (64 + 65536)  # an ABI 1 ring
        handle = k.CreateFileMappingW(None, None, 0x04, 0, size, name)  # PAGE_READWRITE
        self.assertTrue(handle)
        try:
            view = k.MapViewOfFile(handle, 6, 0, 0, 64)
            ctypes.memmove(view, struct.pack("<8sIIII", b"OTSTATE1", 1, 8, 65536, os.getpid()), 24)
            k.UnmapViewOfFile(view)
            with self.assertRaises(ValueError) as refused:
                client.StateReader(share=True, mapping_name=name)
            self.assertIn("ABI 1", str(refused.exception))
        finally:
            k.CloseHandle(handle)


if __name__ == "__main__":
    unittest.main()
