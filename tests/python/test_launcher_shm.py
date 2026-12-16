"""Launcher start removes the Fast DDS shared-memory files killed ROS processes left behind,
skips a file a live process holds open and keeps files that are not Fast DDS's.

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 구성요소 시험  [launcher](../../apps/launcher/launcher.py)
"""
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import launcher  # noqa: E402


class RemoveStaleShmTest(unittest.TestCase):
    def test_removes_stale_skips_open_keeps_others(self):
        """사용 중인 공유 메모리와 다른 파일을 남기고 오래된 항목만 정리"""
        with tempfile.TemporaryDirectory() as name:
            directory = Path(name)
            (directory / "fastrtps_0123abcd").write_bytes(b"x" * 100)
            (directory / "fastrtps_port7411").write_bytes(b"y" * 20)
            (directory / "other.txt").write_bytes(b"z")
            (directory / "fastrtps_dir").mkdir()
            held = (directory / "fastrtps_held").open("wb")  # Windows locks it against deletion
            try:
                held.write(b"h" * 7)
                held.flush()
                self.assertEqual(launcher.remove_stale_shm(directory), (2, 120))
                self.assertTrue((directory / "fastrtps_held").exists())
            finally:
                held.close()
            self.assertFalse((directory / "fastrtps_0123abcd").exists())
            self.assertTrue((directory / "other.txt").exists())
            self.assertTrue((directory / "fastrtps_dir").is_dir())

    def test_missing_directory(self):
        """공유 메모리 폴더가 없을 때 안전하게 종료"""
        with tempfile.TemporaryDirectory() as name:
            self.assertEqual(launcher.remove_stale_shm(Path(name) / "absent"), (0, 0))


if __name__ == "__main__":
    unittest.main()
