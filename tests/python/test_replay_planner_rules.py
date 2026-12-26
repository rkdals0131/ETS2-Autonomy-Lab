"""The planner replay (apps/replay) after P1-8 without ROS, the game or a bag: the report finds the
planner's stop position at a junction without a stop line and its junction turn signal window by the
planner's own rules (world.hpp junction_conflict_stops, junction_yield.hpp junction_blinker), and
replay.py's --install runs the planner of another colcon install folder.

Run: py -3 -m unittest tests.python.test_replay_planner_rules -v   (or pixi run test-python)

검증 수준: 통합 시험  [replay](../../apps/replay/replay.py) [replay_lib](../../apps/replay/replay_lib.py)
"""
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "replay"))
import replay_lib as rl  # noqa: E402
import replay  # noqa: E402


class ShadowReplayTest(unittest.TestCase):
    def test_explicit_checkpoint(self):
        """실게임에서 제외한 신경망은 재생할 때 지정한 가중치와 속도 설정으로만 기록한다."""
        args = ("lane.json", "rules", "stop", [])
        with self.assertRaises(ValueError):
            replay.planner_command(*args, neural="shadow")
        command = replay.planner_command(*args, neural="shadow", neural_log_dir="out", offset=("percent", 9.),
                                         checkpoint=Path("model dir/best.pt"))
        self.assertIn("neural:=shadow", command)
        self.assertIn("neural_args:='--v3 \"" + str(Path("model dir/best.pt")) + "\"'", command)
        self.assertIn("speed_offset_percent:=9.0", command)


class JunctionStopTest(unittest.TestCase):
    def lane(self, width=3.5):
        return rl.Lane({"start_s": 0.0, "lane_width_m": width, "points": [[x, 0.0] for x in range(0, 1201, 5)]})

    def test_junction_stop_position(self):
        """교차로의 목표 정지 위치 계산"""
        lane = self.lane()

        def crossing(s, radius, prefab="4cd14de4dfa67fb5"):
            return {"type": "conflict", "s": s, "prefab": prefab, "kind": "cross", "radius_m": radius, "own_priority": 5,
                    "others": [{"priority": 12, "approach": [[s, -80.0 + 3 * k] for k in range(27)] + [[s, 0.0]]}]}
        j = {"type": "junction", "s": 100.0, "s_end": 170.0, "prefab": "4cd14de4dfa67fb5", "stop_line_s": None}
        # The C++ test's cases (stop_sign_test.cpp WithoutAStopLineBeforeTheFirstConflict, P1-13).
        self.assertEqual(rl.junction_stop_s(j, [crossing(165, 7)], lane), 155.0)
        self.assertAlmostEqual(rl.junction_stop_s(j, [crossing(165, 2.8)], lane), 159.2)
        self.assertAlmostEqual(rl.junction_stop_s(j, [crossing(165, 2.8)], lane, standoff_m=-10), 162.1)
        self.assertEqual(rl.junction_stop_s(j, [crossing(165, 7), crossing(140, 7), crossing(120, 7, "77"), crossing(200, 7)], lane), 130.0)
        self.assertEqual(rl.junction_stop_s(j, [crossing(102, 10)], lane), 100.0)
        self.assertEqual(rl.junction_stop_s(j, [], lane), 100.0)
        self.assertEqual(rl.junction_stop_s(dict(j, stop_line_s=98.0), [crossing(165, 7)], lane), 98.0)
        # The replay's 4cd14de4dfa67fb5 shape (a shallow merge 70.4 m in, radius 21.7): 145.7 (the corner
        # rule alone 147.05; P1-8's 153.05).
        a = math.radians(10)
        approach = [[170.4 - (80 - 80 * k / 27) * math.cos(a), -(80 - 80 * k / 27) * math.sin(a)] for k in range(28)]
        merge = {"type": "conflict", "s": 170.4, "prefab": "4cd14de4dfa67fb5", "kind": "merge", "radius_m": 21.7,
                 "others": [{"priority": 12, "approach": approach}]}
        self.assertAlmostEqual(rl.junction_stop_s(dict(j, s_end=171.4), [merge], lane), 145.7, places=6)
        self.assertAlmostEqual(rl.junction_stop_s(dict(j, s_end=171.4), [merge], lane, standoff_m=-10), 147.05, places=6)

    def test_polyline_distance(self):
        """꺾인 경로까지 최단거리 계산"""
        self.assertAlmostEqual(rl.polyline_distance([[0, 0], [10, 0]], 5, 3), 3.0)
        self.assertAlmostEqual(rl.polyline_distance([[0, 0], [10, 0]], 13, 4), 5.0)
        self.assertEqual(rl.polyline_distance([[0, 0]], 5, 3), math.inf)


class BlinkerWindowTest(unittest.TestCase):
    def test_window(self):
        """방향지시등 선행 작동 시간 평가 구간"""
        self.assertAlmostEqual(rl.blinker_lead_m(85 / 3.6), 70.83, places=2)
        self.assertEqual(rl.blinker_lead_m(5.0), 30.0)
        self.assertEqual(rl.blinker_lead_m(math.nan), 30.0)
        self.assertEqual(rl.blinker_lead_m(None), 30.0)


class InstallTest(unittest.TestCase):
    def test_an_install_with_its_messages_replaces_the_default(self):
        # P1-13: an own build with ets2_msgs takes ros2/install's place everywhere (this process too).
        """대체 ROS 설치의 메시지 경로 적용"""
        default = str(replay.DEFAULT_INSTALL)
        env = {"AMENT_PREFIX_PATH": os.pathsep.join([default, "B"]), "PATH": os.pathsep.join([default + os.sep + "bin", "P"]),
               "PYTHONPATH": os.pathsep.join([default + os.sep + "Lib" + os.sep + "site-packages", "Q"]), "OTHER": "x"}
        with tempfile.TemporaryDirectory() as directory:
            here = Path(directory).resolve()
            (here / "share" / "ets2_msgs").mkdir(parents=True)
            out = replay.install_environment(env, directory)
            self.assertEqual(out["AMENT_PREFIX_PATH"].split(os.pathsep), [str(here), "B"])
            self.assertEqual(out["PATH"].split(os.pathsep), [str(here / "bin"), "P"])
            self.assertEqual(out["PYTHONPATH"].split(os.pathsep), [str(here / "Lib" / "site-packages"), "Q"])
            self.assertEqual(out["CMAKE_PREFIX_PATH"], str(here))
            self.assertEqual(out["OTHER"], "x")

    def test_another_install_comes_first(self):
        """여러 ROS 설치가 있을 때 선택한 설치 우선"""
        env = {"AMENT_PREFIX_PATH": os.pathsep.join(["A", "B"]), "PATH": "P", "OTHER": "x"}
        # The default (ros2/install, already in the pixi environment): unchanged.
        self.assertEqual(replay.install_environment(env, replay.DEFAULT_INSTALL), env)
        with tempfile.TemporaryDirectory() as directory:
            out = replay.install_environment(env, directory)
            here = Path(directory).resolve()
            self.assertEqual(out["AMENT_PREFIX_PATH"].split(os.pathsep), [str(here), "A", "B"])
            self.assertEqual(out["PATH"].split(os.pathsep), [str(here / "bin"), "P"])
            self.assertEqual(out["OTHER"], "x")
            self.assertEqual(env["PATH"], "P")                                  # the caller's left alone
            self.assertEqual(replay.install_environment({}, directory)["AMENT_PREFIX_PATH"], str(here))
        self.assertEqual(replay.DEFAULT_INSTALL, ROOT / "ros2" / "install")


if __name__ == "__main__":
    unittest.main()
