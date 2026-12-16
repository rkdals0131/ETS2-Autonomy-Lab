"""PresentMon phase split and frame statistics.

검증 수준: 단위 시험  [budget](budget.py)
"""
import tempfile
import unittest
from pathlib import Path

from . import budget as B


class PhaseSplitTest(unittest.TestCase):
    """1 tick = 1 ms. off-1 0..1000, on-1 1000..2000.
    off: 100 frames at t = 0, 10, .., 990 of 10 ms, the one at t = 500 of 40 ms.
    on: 50 frames at t = 1000, 1020, .., 1980 of 20 ms, the ones at t = 1000 and 1500 of 30 ms."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        path = Path(self.dir.name) / "pm.csv"
        lines = ["Application,ProcessID,TimeInQPC,MsBetweenPresents,MsGPUBusy"]
        for t in range(0, 1000, 10):
            lines.append(f"eurotrucks2.exe,1,{t},{40 if t == 500 else 10},5.0")
        for t in range(1000, 2000, 20):
            lines.append(f"eurotrucks2.exe,1,{t},{30 if t in (1000, 1500) else 20},NA")
        lines.append("eurotrucks2.exe,1,2000,99,5.0")
        lines.append("chrome.exe,2,1200,1000,5.0")
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        self.frames = B.read_presentmon(path, "eurotrucks2.exe")
        rows = [{"kind": "phase", "phase": n, "qpc": str(t)} for n, t in (("off-1", 0), ("on-1", 1000), ("end", 2000))]
        rows.insert(1, {"kind": "smi", "phase": "off-1", "qpc": "300"})
        self.spans = B.phases(rows)

    def tearDown(self):
        self.dir.cleanup()

    def test_spans(self):
        """상태 전환 시각에 따라 프레임 측정 구간 분리"""
        self.assertEqual(self.spans, [("off-1", 0, 1000), ("on-1", 1000, 2000)])

    def test_stats_per_phase(self):
        """구간별 프레임률과 GPU 사용 시간 집계"""
        s = B.split_frames(self.frames, self.spans, 0)
        off, on = s["off-1"], s["on-1"]
        self.assertEqual(off["frames"], 100)
        self.assertAlmostEqual(off["fps"], 100_000 / 1030)
        self.assertAlmostEqual(off["low1_fps"], 25.0)
        self.assertEqual(off["frame_ms_p99"], 10.0)
        self.assertEqual(off["gpu_busy_ms_p50"], 5.0)
        self.assertEqual(on["frames"], 50)
        self.assertAlmostEqual(on["fps"], 50_000 / 1020)
        self.assertAlmostEqual(on["low1_fps"], 1000 / 30)
        self.assertEqual(on["frame_ms_p99"], 30.0)
        self.assertIsNone(on["gpu_busy_ms_p50"])

    def test_settle_drops_phase_start(self):
        # t = 500 .. 990: 50 frames, 49 x 10 ms + 40 ms
        """전환 직후 안정화 시간을 통계에서 제외"""
        off = B.split_frames(self.frames, self.spans, 500)["off-1"]
        self.assertEqual(off["frames"], 50)
        self.assertAlmostEqual(off["fps"], 50_000 / 530)


if __name__ == "__main__":
    unittest.main()
