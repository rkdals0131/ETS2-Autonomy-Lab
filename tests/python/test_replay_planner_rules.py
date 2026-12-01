"""The planner replay (apps/replay) after P1-8 without ROS, the game or a bag: the report finds the
planner's stop position at a junction without a stop line and its junction turn signal window by the
planner's own rules (world.hpp junction_conflict_stops, junction_yield.hpp junction_blinker), and
replay.py's --install runs the planner of another colcon install folder.

Run: py -3 -m unittest tests.python.test_replay_planner_rules -v   (or pixi run test-python)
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


class JunctionStopTest(unittest.TestCase):
    def lane(self):
        return rl.Lane({"start_s": 0.0, "points": [[x, 0.0] for x in range(0, 1201, 5)]})

    def test_junction_stop_position(self):
        lane = self.lane()

        def crossing(s, radius, prefab="4cd14de4dfa67fb5"):
            return {"type": "conflict", "s": s, "prefab": prefab, "kind": "cross", "radius_m": radius, "own_priority": 5,
                    "others": [{"priority": 12, "approach": [[s, -80.0 + 3 * k] for k in range(27)] + [[s, 0.0]]}]}
        j = {"type": "junction", "s": 100.0, "s_end": 170.0, "prefab": "4cd14de4dfa67fb5", "stop_line_s": None}
        # The C++ test's cases (stop_sign_test.cpp WithoutAStopLineBeforeTheFirstConflict).
        self.assertEqual(rl.junction_stop_s(j, [crossing(165, 7)], lane), 161.5)
        self.assertAlmostEqual(rl.junction_stop_s(j, [crossing(165, 2.8)], lane), 161.6)
        self.assertEqual(rl.junction_stop_s(j, [crossing(165, 7), crossing(140, 7), crossing(120, 7, "77"), crossing(200, 7)], lane), 136.5)
        self.assertEqual(rl.junction_stop_s(j, [crossing(102, 10)], lane), 100.0)
        self.assertEqual(rl.junction_stop_s(j, [], lane), 100.0)
        self.assertEqual(rl.junction_stop_s(dict(j, stop_line_s=98.0), [crossing(165, 7)], lane), 98.0)
        # The replay's 4cd14de4dfa67fb5 shape (a shallow merge 70.4 m in, radius 21.7): 153.05.
        a = math.radians(10)
        approach = [[170.4 - (80 - 80 * k / 27) * math.cos(a), -(80 - 80 * k / 27) * math.sin(a)] for k in range(28)]
        merge = {"type": "conflict", "s": 170.4, "prefab": "4cd14de4dfa67fb5", "kind": "merge", "radius_m": 21.7,
                 "others": [{"priority": 12, "approach": approach}]}
        self.assertAlmostEqual(rl.junction_stop_s(dict(j, s_end=171.4), [merge], lane), 153.05, places=6)

    def test_polyline_distance(self):
        self.assertAlmostEqual(rl.polyline_distance([[0, 0], [10, 0]], 5, 3), 3.0)
        self.assertAlmostEqual(rl.polyline_distance([[0, 0], [10, 0]], 13, 4), 5.0)
        self.assertEqual(rl.polyline_distance([[0, 0]], 5, 3), math.inf)


class BlinkerWindowTest(unittest.TestCase):
    def test_window(self):
        self.assertAlmostEqual(rl.blinker_lead_m(85 / 3.6), 70.83, places=2)
        self.assertEqual(rl.blinker_lead_m(5.0), 30.0)
        self.assertEqual(rl.blinker_lead_m(math.nan), 30.0)
        self.assertEqual(rl.blinker_lead_m(None), 30.0)


class InstallTest(unittest.TestCase):
    def test_another_install_comes_first(self):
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
