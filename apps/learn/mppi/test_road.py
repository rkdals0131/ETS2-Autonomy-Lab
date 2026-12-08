"""Unit tests of the road MPPI (road.py, planner.py). Expected values are worked by hand in the comments."""
import math
import unittest

import numpy as np
import torch

from . import planner as P
from . import road as W


def straight_scene(**extra):
    route = [[x, 0.0] for x in range(-20, 252, 2)]
    lanes = [{"pts": [[x, 0.0] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": 0},
             {"pts": [[x, 3.5] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": -1},
             {"pts": [[x, -3.5] for x in range(150, -62, -2)], "width_m": 3.5, "kind": "road", "rel": None}]
    scene = {"t": 10.0, "pose": [0.0, 0.0, 0.0], "route": route, "lanes": lanes, "objects": [], "lights": [], "junctions": [],
             "stop": {"reason": 0, "distance_m": -1.0}, "teacher": {"want_side": 0},
             "ego": {"v": 10.0, "a": 0.0, "steer": 0.0, "hitch": 0.0, "set_speed": 15.0, "speed_limit": -1.0,
                     "trailer": {"c_m": 0.513, "l2_m": 7.937, "length_m": 13.6}}}
    scene.update(extra)
    return scene


class Margin(unittest.TestCase):
    def test_c9_margin(self):
        # 1 s + 0.2 s per second, at most 3 s: 1, 2, 3, 3.
        np.testing.assert_allclose(W.conflict_margin([0, 5, 10, 20]), [1, 2, 3, 3])


class Frame(unittest.TestCase):
    def test_straight(self):
        pf = W.PathFrame.build([[-20, 0], [0, 0], [120, 0]], 150)
        s, d, c, sn = pf.lookup(torch.tensor([[10.0, 2.0], [50.0, -3.0]]))
        np.testing.assert_allclose(s.numpy(), [10, 50], atol=1e-4)
        np.testing.assert_allclose(d.numpy(), [2, -3], atol=1e-4)
        np.testing.assert_allclose(c.numpy(), [1, 1], atol=1e-6)

    def test_left_arc(self):
        # A left quarter circle of radius 20 about (0, 20) from the origin. The point at 45 degrees on
        # radius 22 lies 2 m right of it (d = -2) at arc length 20 x pi / 4 = 15.708.
        th = np.linspace(0, math.pi / 2, 181)
        route = np.stack([20 * np.sin(th), 20 - 20 * np.cos(th)], 1)
        pf = W.PathFrame.build(route, 40)
        q = torch.tensor([[22 * math.sin(math.pi / 4), 20 - 22 * math.cos(math.pi / 4)]])
        s, d, _, _ = pf.lookup(q)
        self.assertAlmostEqual(float(s[0]), 20 * math.pi / 4, delta=0.1)
        self.assertAlmostEqual(float(d[0]), -2.0, delta=0.1)


class Corridor(unittest.TestCase):
    def test_bounds_and_neighbours(self):
        # Own lane 3.5 m at y 0, a same-direction lane at +3.5, an opposite one at -3.5: left neighbour
        # 3.5, none on the right, edges 3.5 + 1.75 = 5.25 and -1.75.
        sc = straight_scene()
        pf = W.PathFrame.build(sc["route"], 200)
        st = W.Stations.build(pf, sc)
        k = int(round((20 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.left[k], 3.5, places=3)
        self.assertTrue(math.isnan(st.right[k]))
        self.assertAlmostEqual(st.edge_left[k], 5.25, places=3)
        self.assertAlmostEqual(st.edge_right[k], -1.75, places=3)


class Rollout(unittest.TestCase):
    def test_delay_lag_and_rate_limit(self):
        # dt 0.1, lag 0.4 s (0.25 per step), steering held one step. A rate request of 10 rad/s is cut to
        # 0.83 x 0.707 = 0.58681 rad/s: front angle 0 after step 1, 0.058681 after step 2. Acceleration
        # request 1 from 0: a1 = 0.25, a2 = 0.25 + 0.75 x 0.25 = 0.4375; v1 = 0.025, v2 = 0.06875.
        cfg = P.Config()
        u = torch.zeros((1, cfg.horizon, 2))
        u[..., 0] = 10.0
        u[..., 1] = 1.0
        _, v, a, delta = P.rollout(cfg, P.R.RigModel(), torch.zeros(4), torch.tensor([0.0, 0.0, 0.0]), u, False)
        self.assertAlmostEqual(float(delta[0, 0]), 0.0, places=7)
        self.assertAlmostEqual(float(delta[0, 1]), 0.058681, places=5)
        np.testing.assert_allclose(a[0, :2].numpy(), [0.25, 0.4375], atol=1e-6)
        np.testing.assert_allclose(v[0, :2].numpy(), [0.025, 0.06875], atol=1e-6)

    def test_speed_stays_at_zero(self):
        # From 1 m/s, request -4: a = -1, -1.75, -2.3125, -2.734375, -3.05078; v = 0.9, 0.725, 0.49375,
        # 0.2203125, then max(0, 0.2203 - 0.3051) = 0. Then request +1.2 from step 7: a7 = -3.28809 +
        # (1.2 + 3.28809) x 0.25 = -2.16606, still braking, v7 = 0; the speed rises only once a > 0.
        cfg = P.Config()
        u = torch.zeros((1, cfg.horizon, 2))
        u[0, :6, 1] = -4.0
        u[0, 6:, 1] = 1.2
        _, v, a, _ = P.rollout(cfg, P.R.RigModel(), torch.zeros(4), torch.tensor([0.0, 1.0, 0.0]), u, False)
        np.testing.assert_allclose(v[0, :4].numpy(), [0.9, 0.725, 0.49375, 0.2203125], atol=1e-5)
        self.assertEqual(float(v[0, 4]), 0.0)
        self.assertAlmostEqual(float(a[0, 6]), -2.16606, places=4)
        self.assertEqual(float(v[0, 6]), 0.0)
        first = int(np.argmax(a[0].numpy() > 0))
        self.assertEqual(float(v[0, first - 1]), 0.0)
        self.assertGreater(float(v[0, first]), 0.0)


class Raster(unittest.TestCase):
    def test_time_margin(self):
        # A 4 x 2 m box crossing at x 50 northwards at 10 m/s from y -20 (y = -20 + f at frame f, dt
        # 0.1), no growth. The cell centred (50.25, 0.25) is inside while |y - 0.25| <= 2: frames 19-22.
        # Margin frames round((1 + 0.02 f) / 0.1): frame 8 reaches 8 + 12 = 20 (conflict), frame 7
        # reaches 7 + 11 = 18 (none); frame 30 reaches back to 30 - 16 = 14 (conflict), frame 45 back to
        # 45 - 19 = 26 (none).
        f = np.arange(81)
        cen = np.stack([np.full(81, 50.0), -20.0 + f], 1)[None]
        yaw = np.full((1, 81), math.pi / 2)
        r = W.build_raster(cen, yaw, np.array([[2.0, 1.0]]), np.array([True]), 0.1, 0.0, "cpu")
        p = torch.tensor([50.25, 0.25])
        val = {k: int(r.at(p, torch.tensor(k))) for k in (7, 8, 18, 19, 22, 23, 30, 45)}
        self.assertEqual([val[k] & 1 for k in (18, 19, 22, 23)], [0, 1, 1, 0])
        self.assertEqual([(val[k] >> 1) & 1 for k in (7, 8, 30, 45)], [0, 1, 1, 0])


class Lines(unittest.TestCase):
    def test_light_and_route_end(self):
        # Red with 5 s left, stopped for at 30 m (light token 30.2 m, within 0.5 m): one line at
        # s_front0 + 30.2 red until 5 s; the route line ending 100 m ahead of a 200 m reach: a stop line at
        # 100 + 5.2 - 4 = 101.2.
        sc = {"stop": {"reason": 1, "distance_m": 30.0}, "lights": [[30.2, 2, 5.0]]}
        out = W.stop_lines(sc, 5.2, 100.0, 200.0)
        self.assertEqual(len(out), 2)
        self.assertAlmostEqual(out[0].s, 35.4)
        self.assertEqual(out[0].windows, [(0.0, 5.0, "red")])
        self.assertTrue(out[0].stopped_for)
        self.assertEqual(out[1].kind, "route_end")
        self.assertAlmostEqual(out[1].s, 101.2)


class Choice(unittest.TestCase):
    def test_hysteresis(self):
        # Kept branch 0 at 100: margin max(30, 0.1 x 100) = 30. 95 does not beat it, 60 does (< 70).
        cfg = P.Config()
        lat = ["lane", "lane"]
        self.assertEqual(P.choose(cfg, np.array([100.0, 95.0]), 0, lat, 10.0), 0)
        self.assertEqual(P.choose(cfg, np.array([100.0, 60.0]), 0, lat, 10.0), 1)
        # A lateral switch 1 s after the last one waits (hold 2 s) unless the kept branch crosses a line.
        self.assertEqual(P.choose(cfg, np.array([100.0, 60.0]), 0, ["lane", "left"], 1.0), 0)
        self.assertEqual(P.choose(cfg, np.array([cfg.w_line + 1.0, 60.0]), 0, ["lane", "left"], 1.0), 1)


class Stitch(unittest.TestCase):
    def test_start_on_last_answer(self):
        # Last answer at t 10 from pose (0, 0, 0): x = 10 t on y = 0. At t 10.15 it is at x 1.5.
        # Truck at (1.4, 0.1, 0): the start is (0.1, -0.1) in its frame. Truck at (1.5, 0, 0.05): (0, 0)
        # with yaw -0.05. Truck 0.6 m off, or 0.2 rad off: no start (restart at the truck).
        cfg = P.Config(stitch_m=0.5)
        t = np.arange(cfg.horizon + 1) * cfg.dt
        rows = np.stack([10 * t, 0 * t, 0 * t, 0 * t], 1)
        plan = (10.0, np.zeros(3), rows)
        np.testing.assert_allclose(P.stitch(cfg, plan, 10.15, np.array([1.4, 0.1, 0.0])), [0.1, -0.1, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(P.stitch(cfg, plan, 10.15, np.array([1.5, 0.0, 0.05])), [0.0, 0.0, -0.05, 0.0], atol=1e-9)
        self.assertIsNone(P.stitch(cfg, plan, 10.15, np.array([1.5, 0.6, 0.0])))
        self.assertIsNone(P.stitch(cfg, plan, 10.15, np.array([1.5, 0.0, 0.2])))
        self.assertIsNone(P.stitch(cfg, plan, 11.5, np.array([15.0, 0.0, 0.0])))


class Dummy(P.SeedProvider):
    label = "dummy"

    def __init__(self, weight):
        self.weight = weight

    def provide(self, ctx):
        return [P.Proposal(np.zeros((ctx["cfg"].horizon, 2)), None)]


class Providers(unittest.TestCase):
    def test_allocate(self):
        nom, geo = P.NominalProvider(0.25), P.GeometricProvider(0.25)
        # Equal weights: 100 / 3 = 33.3 each, the one left over to the first: 34, 33, 33.
        self.assertEqual(P.allocate(100, [nom, geo, Dummy(1.0)], [2, 3, 1]), [34, 33, 33])
        # Dummy weight 10: 1/12 each is below the 0.25 floor, so 25 + 25 and the dummy 50.
        self.assertEqual(P.allocate(100, [nom, geo, Dummy(10.0)], [2, 3, 1]), [25, 25, 50])
        # No nominal proposals: geometric 1/11 < 0.25 -> 25, the dummy the other 75.
        self.assertEqual(P.allocate(100, [nom, geo, Dummy(10.0)], [0, 3, 1]), [0, 25, 75])

    def test_dummy_share_in_samples(self):
        # 200 samples, a dummy of weight 10. First call: no nominal yet, geometric floor 0.25 -> 50,
        # dummy 150. Next call 0.1 s later: nominal and geometric at their floors, 50 + 50, dummy 100.
        cfg = P.Config(samples=200)
        mp = P.RoadMppi(cfg, device="cpu", providers=[P.NominalProvider(0.25), P.GeometricProvider(0.25), Dummy(10.0)], graph=False)
        sc = straight_scene()
        mp.solve(sc)
        self.assertEqual(mp.last_alloc, {"nominal": 0, "geometric": 50, "dummy": 150})
        self.assertEqual(mp.last_source.count("dummy"), 150)
        mp.solve(straight_scene(t=10.1))
        self.assertEqual(mp.last_alloc, {"nominal": 50, "geometric": 50, "dummy": 100})
        self.assertEqual(mp.last_source.count("nominal"), 50)


class Drive(unittest.TestCase):
    def test_stop_line_and_free_road(self):
        # A free straight road at 10 m/s toward 15 m/s set speed: the answer speeds up and stays within
        # 0.3 m of the lane centre over the first 3 s (the part followed before the next answers). A stop in
        # force 30 m ahead: the answer's front (axle + 5.2 m) stays behind the line and the truck stands.
        cfg = P.Config(samples=512)
        mp = P.RoadMppi(cfg, device="cpu", graph=False)
        a = mp.solve(straight_scene())
        rows = np.array(a["traj"])
        self.assertEqual(a["lever"], 0)
        self.assertGreater(rows[-1, 4], 10.0)
        self.assertLess(np.abs(rows[rows[:, 0] <= 3.0, 2]).max(), 0.3)
        mp = P.RoadMppi(cfg, device="cpu", graph=False)
        a = mp.solve(straight_scene(stop={"reason": 5, "distance_m": 30.0}))
        rows = np.array(a["traj"])
        self.assertLess(rows[:, 1].max() + 5.2, 30.0 + 5.2 + cfg.line_tolerance_m)
        self.assertLess(rows[-1, 4], 0.5)


if __name__ == "__main__":
    unittest.main()
