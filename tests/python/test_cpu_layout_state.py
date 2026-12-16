"""cpu_layout: the original affinities are on disk before the first change, and a later
launcher (or --restore) puts back exactly the processes that still run. Win32 calls are fakes.

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 단위 시험  [cpu_layout](../../apps/launcher/cpu_layout.py)
"""
from pathlib import Path
import sys
import tempfile
import types
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import cpu_layout  # noqa: E402

GAME, VIEWER, MAIN_TID, OTHER_TID = 4000, 5000, 11, 12


class Fakes:
    def __init__(self, state):
        self.state = state
        self.processes = {GAME: [111, 0xFFFF, 0x20], VIEWER: [222, 0xFFFF, 0x20]}  # created, affinity, priority
        self.threads = {MAIN_TID: 0xFFFF, OTHER_TID: 0xFFFF}
        self.calls = []

    def info(self, pid):
        p = self.processes.get(pid)
        return tuple(p) if p else None

    def process(self, pid, mask=None, priority=None):
        self.calls.append(("process", pid, mask, priority, self.state.exists()))
        if pid not in self.processes:
            return False
        if mask is not None:
            self.processes[pid][1] = mask
        if priority is not None:
            self.processes[pid][2] = priority
        return True

    def thread(self, tid, mask):
        self.calls.append(("thread", tid, mask))
        self.threads[tid] = mask
        return True


class LayoutStateTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.state = Path(self.dir.name) / "state" / "cpu_layout.json"
        self.fake = Fakes(self.state)
        self.saved = {name: getattr(cpu_layout, name) for name in ("process_info", "_process", "_thread", "_threads", "pids")}
        cpu_layout.process_info = self.fake.info
        cpu_layout._process = self.fake.process
        cpu_layout._thread = self.fake.thread
        cpu_layout._threads = lambda pid: list(self.fake.threads) if pid == GAME else []
        cpu_layout.pids = lambda image: [VIEWER]
        self.plan = types.SimpleNamespace(all=0xFFFF, game=0x00FF, main=0x0004, game_rest=0x00F3, helpers=0xFF00)

    def tearDown(self):
        for name, value in self.saved.items():
            setattr(cpu_layout, name, value)
        self.dir.cleanup()

    def apply(self):
        layout = cpu_layout.Layout(GAME, MAIN_TID, plan=self.plan, state=self.state)
        layout.refresh()
        return layout

    def test_state_written_before_the_first_change(self):
        """CPU 배치 변경 전 원래 설정 기록"""
        self.apply()
        changes = [c for c in self.fake.calls if c[0] == "process"]
        self.assertTrue(all(c[4] for c in changes), changes)  # the file existed at every change
        self.assertEqual(self.fake.processes[GAME][1], 0x00FF)
        self.assertEqual(self.fake.threads, {MAIN_TID: 0x0004, OTHER_TID: 0x00F3})
        self.assertEqual(self.fake.processes[VIEWER][1:], [0xFF00, cpu_layout.BELOW_NORMAL])

    def test_stop_restores_and_clears(self):
        """종료 시 원래 프로세서 배치 복원"""
        self.apply().restore()
        self.assertFalse(self.state.exists())
        self.assertEqual(self.fake.processes[GAME], [111, 0xFFFF, 0x20])
        self.assertEqual(self.fake.processes[VIEWER], [222, 0xFFFF, 0x20])
        self.assertEqual(self.fake.threads, {MAIN_TID: 0xFFFF, OTHER_TID: 0xFFFF})

    def test_killed_launcher_is_undone_on_the_next_start(self):
        """런처 강제 종료 후 다음 시작에서 이전 배치 복구"""
        self.apply()  # ... and the launcher dies here: nothing restored, the file stays
        self.assertTrue(self.state.exists())
        self.fake.calls.clear()
        self.assertEqual(sorted(cpu_layout.restore_leftover(self.state)), [GAME, VIEWER])
        self.assertFalse(self.state.exists())
        self.assertEqual(self.fake.processes[GAME][1], 0xFFFF)
        self.assertEqual(self.fake.threads, {MAIN_TID: 0xFFFF, OTHER_TID: 0xFFFF})
        self.assertEqual(self.fake.processes[VIEWER][1:], [0xFFFF, 0x20])
        # The game's priority was never changed, so it is not written back.
        self.assertIn(("process", GAME, 0xFFFF, None, True), self.fake.calls)
        # The process mask goes back before the threads (a thread mask must be a subset of it).
        order = [c[0] for c in self.fake.calls]
        self.assertLess(order.index("process"), order.index("thread"))

    def test_restarted_game_is_not_touched(self):
        """재시작한 게임에 이전 프로세스 설정을 적용하지 않음"""
        self.apply()
        self.fake.processes[GAME][0] = 999  # the same pid now names another process
        del self.fake.processes[VIEWER]  # and the viewer is gone
        self.fake.calls.clear()
        self.assertEqual(cpu_layout.restore_leftover(self.state), [])
        self.assertEqual(self.fake.calls, [])
        self.assertFalse(self.state.exists())

    def test_no_file_nothing_to_do(self):
        """복원 기록이 없으면 CPU 설정 유지"""
        self.assertIsNone(cpu_layout.restore_leftover(self.state))


if __name__ == "__main__":
    unittest.main()
