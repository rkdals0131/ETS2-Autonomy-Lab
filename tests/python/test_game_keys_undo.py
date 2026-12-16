"""game_keys.UNDO: held keys and console settings mirrored to a state file, undone after a
kill, and a Ctrl+C during cleanup that only ends waits. SendInput and the console are fakes;
nothing reaches the game.

Run: py -3 -m unittest discover -s tests/python -v

검증 수준: 구성요소 시험  [game_keys](../../apps/sysid/game_keys.py) [sysid_drive](../../apps/sysid/sysid_drive.py)
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "sysid"))
import game_keys  # noqa: E402
import sysid_drive  # noqa: E402


class UndoTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name) / "state" / "game_keys.json"
        self.sent = []
        self.saved = game_keys.UNDO, game_keys._send
        game_keys.UNDO = game_keys.Undo(self.path)
        game_keys._send = lambda scan, down: self.sent.append((scan, down))

    def tearDown(self):
        game_keys.UNDO, game_keys._send = self.saved
        self.dir.cleanup()

    def state(self):
        return json.loads(self.path.read_text(encoding="utf-8"))

    def test_key_is_recorded_before_down_and_cleared_after_up(self):
        """키 누름 전 복구 상태 기록과 키 해제 후 정리"""
        seen_at_down = []
        game_keys._send = lambda scan, down: (seen_at_down.append(self.path.exists()) if down else None,
                                              self.sent.append((scan, down)))
        game_keys.key(game_keys.ENGINE_BRAKE, True)
        self.assertEqual(seen_at_down, [True])  # on disk before the key went down
        self.assertEqual(self.state()["keys"], [game_keys.ENGINE_BRAKE])
        self.assertEqual(self.state()["pid"], os.getpid())
        game_keys.key(game_keys.ENGINE_BRAKE, False)
        self.assertFalse(self.path.exists())
        self.assertEqual(self.sent, [(game_keys.ENGINE_BRAKE, True), (game_keys.ENGINE_BRAKE, False)])

    def test_tapper_and_typing_leave_nothing(self):
        """일회성 키 입력 후 눌린 키가 남지 않음"""
        tapper = game_keys.Tapper(hold=0.0, gap=0.0)
        tapper.press(game_keys.GEAR_UP)
        self.assertEqual(self.state()["keys"], [game_keys.GEAR_UP])
        tapper.update()
        game_keys.type_text("g_x 1")
        self.assertFalse(self.path.exists())

    def test_setting_recorded_until_restored(self):
        """게임 설정 복원 전까지 원래 값 보존"""
        game_keys.UNDO.changing("g_retarder_auto", 1)
        game_keys.UNDO.changing("g_retarder_auto", 0)  # the first original wins
        self.assertEqual(self.state()["settings"], {"g_retarder_auto": "1"})
        game_keys.UNDO.restored("g_retarder_auto")
        self.assertFalse(self.path.exists())

    def write_left_over(self, pid, started, keys=(48, 0x52), settings=None):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps({"pid": pid, "started": started, "script": "brake_test.py",
                                         "keys": list(keys), "settings": settings or {}}))

    def test_killed_run_is_undone_by_the_next(self):
        # A run killed with B and numpad 0 down and the automatic engine brake off.
        """이전 실행 강제 종료 후 입력 상태 복구"""
        self.write_left_over(999999, 1, settings={"g_motor_brake_auto": "1"})
        left = game_keys.UNDO.adopt()
        self.assertEqual(left["script"], "brake_test.py")
        game_keys.UNDO.let_go()
        self.assertEqual(sorted(self.sent), [(48, False), (0x52, False)])
        self.assertEqual(self.state()["settings"], {"g_motor_brake_auto": "1"})  # still owed
        self.assertEqual(self.state()["pid"], os.getpid())  # now ours
        speeds, typed = iter([4.0, None, 0.1]), []
        ok = game_keys.restore_settings(lambda: next(speeds), say=lambda *a: None, quiet_s=0.0,
                                        type_console=lambda *c, **k: typed.extend(c))
        self.assertTrue(ok)
        self.assertEqual(typed, ["g_motor_brake_auto 1"])  # typed only once the truck stood still
        self.assertFalse(self.path.exists())

    def test_live_owner_is_not_touched(self):
        """활성 프로세스의 입력 상태 복원을 거부"""
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
        try:
            self.write_left_over(child.pid, game_keys.started(child.pid))
            with self.assertRaises(RuntimeError):
                game_keys.UNDO.adopt()
            self.assertEqual(self.sent, [])
        finally:
            child.kill()
            child.wait()

    def test_second_ctrl_c_during_cleanup_only_ends_waits(self):
        """정리 도중 두 번째 중단 요청이 대기만 끝내는지 확인"""
        game_keys.key(game_keys.ENGINE_BRAKE, True)
        game_keys.UNDO.changing("g_retarder_auto", 1)
        with game_keys.cleanup():
            signal.raise_signal(signal.SIGINT)  # does not raise here
            time.sleep(0.05)
            self.assertTrue(game_keys.INTERRUPTED.is_set())
            ok = game_keys.restore_settings(lambda: 5.0, say=lambda *a: None,
                                            type_console=lambda *c, **k: self.fail("typed into a moving truck"))
        self.assertFalse(ok)
        self.assertIs(signal.getsignal(signal.SIGINT), signal.default_int_handler)
        self.assertIn((game_keys.ENGINE_BRAKE, False), self.sent)  # leaving cleanup let the key up
        self.assertEqual(self.state(), {**self.state(), "keys": [], "settings": {"g_retarder_auto": "1"}})
        with self.assertRaises(KeyboardInterrupt):  # outside cleanup Ctrl+C raises again
            signal.raise_signal(signal.SIGINT)
            time.sleep(0.05)

    def test_recover_keys_only_needs_no_game(self):
        """게임 없이 남은 키 해제"""
        self.write_left_over(999999, 1, keys=(game_keys.LIFT_AXLE,))
        self.assertTrue(sysid_drive.recover(say=lambda *a: None))
        self.assertEqual(self.sent, [(game_keys.LIFT_AXLE, False)])
        self.assertFalse(self.path.exists())

    def test_recover_without_game_keeps_settings(self):
        """게임이 꺼져 있으면 설정 복원 정보를 보존"""
        self.write_left_over(999999, 1, keys=(), settings={"g_retarder_auto": "1"})
        saved = sysid_drive._game_pid
        sysid_drive._game_pid = lambda: (_ for _ in ()).throw(FileNotFoundError("pipe absent"))
        try:
            self.assertFalse(sysid_drive.recover(say=lambda *a: None))
        finally:
            sysid_drive._game_pid = saved
        self.assertEqual(self.state()["settings"], {"g_retarder_auto": "1"})


class PedalIntegralTest(unittest.TestCase):
    def test_integral_uses_frame_time(self):
        """프레임 시간에 따라 속도 오차 적분"""
        s = sysid_drive.Session.__new__(sysid_drive.Session)
        s.vi, s.vi_us = 0.0, None
        for i in range(60):  # 1 s at 60 fps, error 1 m/s: the old e/60 per frame
            s.pedals({"speed": 9.0, "sim_us": i * 16667}, 10.0)
        self.assertAlmostEqual(s.vi, 1.0, places=2)
        s.vi, s.vi_us = 0.0, None
        for i in range(30):  # 1 s at 30 fps: the same integral (the old code gave 0.5)
            s.pedals({"speed": 9.0, "sim_us": i * 33333}, 10.0)
        self.assertAlmostEqual(s.vi, 1.0, places=1)
        before = s.vi
        s.pedals({"speed": 9.0, "sim_us": 29 * 33333}, 10.0)  # the same frame again
        self.assertEqual(s.vi, before)
        s.pedals({"speed": 9.0, "sim_us": 29 * 33333 + 5_000_000}, 10.0)  # a 5 s pause adds 0.1 s
        self.assertAlmostEqual(s.vi, before + 0.1, places=6)


if __name__ == "__main__":
    unittest.main()
