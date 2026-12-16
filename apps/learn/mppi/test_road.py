"""Unit tests of the road MPPI (road.py, planner.py). Expected values are worked by hand in the comments.

검증 수준: 구성요소 시험  [road](road.py) [planner](planner.py) [native](native.py)
"""
import dataclasses
import math
import os
import pathlib
import re
import unittest

import numpy as np
import torch

from . import native as NV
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


def exit_after_point_scene():
    """The own lane at y 0, then a right neighbour at y -3.5 to x 40 bending off at a quarter slope to x 50
    (y -6), a lane of two equal points where it ends, and its successor going on at the same slope: y = -3.5 -
    0.25 (x - 40), -13.5 at x 80. The successor lies 6 m or more aside, past the adjacent band (1.5 x 3.5 = 5.25
    m), so only the neighbour's successor list reaches it."""
    sc = straight_scene()
    sc["lanes"] = sc["lanes"][:1] + [
        {"pts": [[x, -3.5 - 0.25 * max(x - 40, 0)] for x in range(-60, 52, 2)], "width_m": 3.5, "kind": "road", "rel": 1},
        {"pts": [[50.0, -6.0], [50.0, -6.0]], "width_m": 3.5, "kind": "junction", "rel": None},
        {"pts": [[x, -3.5 - 0.25 * (x - 40)] for x in range(50, 162, 2)], "width_m": 3.5, "kind": "road", "rel": None}]
    return sc


class Margin(unittest.TestCase):
    def test_c9_margin(self):
        # 1 s + 0.2 s per second, at most 2 s: 1, 1.5, 2, 2, 2.
        """교차로 충돌 유형별 시간 여유 산출"""
        np.testing.assert_allclose(W.conflict_margin([0, 2.5, 5, 10, 20]), [1, 1.5, 2, 2, 2])

    def test_lets_through(self):
        # The truck in the zone 10.6-13.3 s; a vehicle at 10 m/s, taken 1 s further on, 34.75 m short of the zone when
        # the truck reaches it (zone at 15.075 s): it stays 3 m + 1 s * its speed short of it through 2.7 s braking
        # a >= (27 + 3 + 10 - 34.75) / (2.7^2 / 2 + 2.7) = 0.827 m/s^2; 6 m nearer (14.475 s) a >= 1.773 m/s^2.
        """상대 차량을 먼저 보내는 조건의 경계"""
        c = {"on": True, "decel_mps2": 1.0, "gap_m": 3.0, "headway_s": 1.0, "lead_s": 1.0}
        self.assertTrue(P.lets_through(10.0, 15.075, 10.6, 13.3, c))
        self.assertFalse(P.lets_through(10.0, 14.475, 10.6, 13.3, c))
        self.assertTrue(P.lets_through(10.0, 14.475, 10.6, 13.3, dict(c, decel_mps2=2.0)))
        self.assertFalse(P.lets_through(10.0, 15.075, 10.6, 13.3, dict(c, on=False)))
        self.assertFalse(P.lets_through(10.0, 15.075, 10.6, 13.3, None))


class Frame(unittest.TestCase):
    def test_terminal_tangent_does_not_take_over_the_origin(self):
        # The return ramp ends 32 m before its tangent crosses the truck. The first leg is 4 m away.
        """경로 끝의 연장선이 출발점 투영을 가로채지 않음"""
        route = [[-20, 4], [25, 4], [25, 50], [0, 50], [0, 32]]
        for native in ([None, NV.Native(NV.load())] if NV.load() else [None]):
            pf = W.PathFrame.build(route, 50, native=native)
            self.assertAlmostEqual(pf.length_given, 25 + 46 + 25 + 18)
            np.testing.assert_allclose(pf.xy[np.argmin(np.abs(pf.s))], [0, 4])
            # Still extrapolate at a real end for a truck already beyond it.
            self.assertAlmostEqual(W.PathFrame.build([[-15, 0], [-3, 0]], 10, native=native).length_given, -3)

    def test_straight(self):
        """직선에서 진행거리와 횡편차 분리"""
        pf = W.PathFrame.build([[-20, 0], [0, 0], [120, 0]], 150)
        s, d, c, sn = pf.lookup(torch.tensor([[10.0, 2.0], [50.0, -3.0]]))
        np.testing.assert_allclose(s.numpy(), [10, 50], atol=1e-4)
        np.testing.assert_allclose(d.numpy(), [2, -3], atol=1e-4)
        np.testing.assert_allclose(c.numpy(), [1, 1], atol=1e-6)

    def test_left_arc(self):
        # A left quarter circle of radius 20 about (0, 20) from the origin. The point at 45 degrees on
        # radius 22 lies 2 m right of it (d = -2) at arc length 20 x pi / 4 = 15.708.
        """좌회전 원호에서 진행거리와 바깥쪽 횡편차 계산"""
        th = np.linspace(0, math.pi / 2, 181)
        route = np.stack([20 * np.sin(th), 20 - 20 * np.cos(th)], 1)
        pf = W.PathFrame.build(route, 40)
        q = torch.tensor([[22 * math.sin(math.pi / 4), 20 - 22 * math.cos(math.pi / 4)]])
        s, d, _, _ = pf.lookup(q)
        self.assertAlmostEqual(float(s[0]), 20 * math.pi / 4, delta=0.1)
        self.assertAlmostEqual(float(d[0]), -2.0, delta=0.1)


class Corridor(unittest.TestCase):
    def test_double_left_turn_balances_axle_radii(self):
        # R = 15 m. Squared radius lost = (7^2 - .5^2) + (8^2 - 1.5^2) = 110.5.
        # Shifting the tractor to the right by 110.5/(4*15) puts the last axle as far left.
        """연속 좌회전 시 차축별 회전 반경 차이를 줄이는 경로"""
        sc = straight_scene()
        pf = W.PathFrame.build(sc["route"], 60)
        st = W.Stations.build(pf, sc)
        pf.heading[:] = pf.s / 15
        st.junction[:] = (pf.s >= 0) & (pf.s <= 20)
        near = P.NR.decode(P.NR.encode(np.zeros((80, 240), bool), -10, -10, 0))
        m = P.R.RigModel(trailer_wheelbase_m=7, hitch_offset_m=.5, second_wheelbase_m=8, second_offset_m=1.5)
        shift, spread = P.articulated_turn(m, pf, st, near, 1.25)
        self.assertAlmostEqual(shift[pf.s == 10].item(), -110.5 / 60, places=5)
        self.assertGreater(spread[pf.s == 30].item(), 0)   # last axle in the turn
        self.assertEqual(spread[pf.s == 40].item(), 0)    # both axles clear
        self.assertIsNone(P.articulated_turn(m, pf, st, None, 1.25))
        self.assertIsNone(P.articulated_turn(P.R.RigModel(), pf, st, near, 1.25))

    def test_bounds_and_neighbours(self):
        # Own lane 3.5 m at y 0, a same-direction lane at +3.5, an opposite one at -3.5: left neighbour
        # 3.5, none on the right, edges 3.5 + 1.75 = 5.25 and -1.75.
        """양옆 차로 중심과 외곽 경계 거리 계산"""
        sc = straight_scene()
        pf = W.PathFrame.build(sc["route"], 200)
        st = W.Stations.build(pf, sc)
        k = int(round((20 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.left[k], 3.5, places=3)
        self.assertTrue(math.isnan(st.right[k]))
        self.assertAlmostEqual(st.edge_left[k], 5.25, places=3)
        self.assertAlmostEqual(st.edge_right[k], -1.75, places=3)

    def test_lane_of_one_repeated_point(self):
        # A recorded junction lane given as two equal points (-145.41, -30.4) twice: it has no extent, so
        # it is no lane; the corridor is the one of the three lanes alone (left 3.5, edges 5.25 and -1.75).
        """같은 점만 반복된 차로 입력에서 도로 폭 유지"""
        sc = straight_scene()
        sc["lanes"] = sc["lanes"] + [{"pts": [[10.0, -1.0], [10.0, -1.0]], "width_m": 4.5, "kind": "junction", "rel": None}]
        lanes, dense = W.lane_points(sc)
        self.assertEqual(len(lanes), 3)
        self.assertEqual(len(dense), 3)
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.trailer_length = 13.6
        w = mp.world(sc)
        st = w["st"]
        k = int(round((20 - w["pf"].s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.left[k], 3.5, places=3)
        self.assertAlmostEqual(st.edge_left[k], 5.25, places=3)
        self.assertAlmostEqual(st.edge_right[k], -1.75, places=3)

    def test_diverging_neighbour_carries_the_target(self):
        # A same-direction lane at y -3.5 to x 40, then its successor turning off at a quarter slope:
        # y = -3.5 - 0.25 (x - 40). It leaves the adjacent band (1.5 x 3.5 = 5.25 m aside) at x 47; past
        # that its centre is the right target: -13.5 at x 80, within 0.25 x 0.5 m (the lane's points every
        # 1 m along it go to the nearest station). The right branch (near section 10 to 50 m at 10 m/s) exists
        # when side branches do not wait for the planner's request.
        """갈라지는 옆 차로를 목표로 선택할 수 있는지 확인"""
        sc = straight_scene()
        sc["lanes"] = sc["lanes"][:2] + [
            {"pts": [[x, -3.5] for x in range(-60, 42, 2)], "width_m": 3.5, "kind": "road", "rel": 1},
            {"pts": [[x, -3.5 - 0.25 * (x - 40)] for x in range(40, 162, 2)], "width_m": 3.5, "kind": "road", "rel": None}]
        pf = W.PathFrame.build(sc["route"], 200)
        st = W.Stations.build(pf, sc)
        k = int(round((80 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.right[k], -13.5, delta=0.125)
        mp = P.RoadMppi(P.Config(samples=64, side_on_request=0), device="cpu", graph=False)
        mp.trailer_length = 13.6
        self.assertIn("right/go", {f"{b.lateral}/{b.longitudinal}" for b in mp.branches(sc, mp.world(sc))})

    def test_successor_past_a_lane_of_equal_points(self):
        # exit_after_point_scene: chunks 0-3, lane points of chunks 0, 1 and 3 only. The neighbour's successor
        # is chunk 3, its lane points third: the right target at x 80 is the successor's -13.5 (within 0.125, as
        # above), and the solve answers.
        """길이 없는 차로를 건너뛰고 다음 구간으로 연결"""
        sc = exit_after_point_scene()
        self.assertEqual([[int(j) for j in s] for s in W.lane_chunks(sc)[1]][1], [3, 2])
        self.assertEqual(W.lane_numbers(sc), ([0, 1, -1, 2], [0, 1, 3]))
        pf = W.PathFrame.build(sc["route"], 200)
        st = W.Stations.build(pf, sc)
        k = int(round((80 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.right[k], -13.5, delta=0.125)
        mp = P.RoadMppi(P.Config(samples=64, native=False), device="cpu", graph=False)
        self.assertEqual(len(mp.solve(sc)["controls"]["accel"]), 80)


class CurvesPast(unittest.TestCase):
    def test_acceleration_after_leaving_a_low_speed_turn(self):
        # Leave the turn at 2 m/s. Four metres later at 1 m/s², 12 m²/s² is reachable.
        # A lower limit behind the axle must not hold the truck back.
        """저속 곡선을 빠져나온 뒤 가속 한계 적용"""
        s = np.array([-1., 0., 5., 9., 15.])
        v = W.accel_limit(np.array([0., 4., 2., 15., 3.]), s, 0., 1.)
        np.testing.assert_allclose(v, [0., 4., 2., math.sqrt(12), 3.])

    def test_far_curve_caps_the_last_station(self):
        # Stations 0..100 m at 20 m/s; a curve row 300 m ahead of |curvature| 0.02 with lateral 2 m/s^2 and
        # deceleration 0.5 m/s^2: curve speed sqrt(2 / 0.02) = 10 m/s; the last station sqrt(100 + 2 0.5 200) =
        # sqrt(300) = 17.32, station 50 sqrt(300 + 50) = 18.71, station 0 sqrt(400) = 20. A row inside the stations
        # (60 m, its curve already in the stations' own curvature) and one of curvature 0 change nothing.
        """예측 구간 밖의 급곡선에 맞춰 끝 지점 속도 제한"""
        s = np.arange(0.0, 101.0)
        scene = {"ego": {"style": {"curve_lateral_mps2": 2.0, "curve_deceleration_mps2": 0.5}},
                 "curves": [[60.0, 0.05], [300.0, 0.02], [400.0, 0.0]]}
        v = W.curves_past(np.full(len(s), 20.0), s, scene)
        self.assertAlmostEqual(v[100], math.sqrt(300), places=6)
        self.assertAlmostEqual(v[50], math.sqrt(350), places=6)
        self.assertAlmostEqual(v[0], 20.0, places=6)
        same = np.full(len(s), 20.0)
        self.assertIs(W.curves_past(same, s, {"ego": scene["ego"], "curves": [[60.0, 0.05]]}), same)


class Rollout(unittest.TestCase):
    @unittest.skipUnless(torch.cuda.is_available(), "CUDA graphs")
    def test_attachment_and_tag_axle_change_the_replayed_motion(self):
        # Two attachments of the same topology. Replaying the first geometry for the
        # second would give a different path for the tractor and both hitch angles.
        """트레일러 체결과 보조축 상태에 따라 재현 궤적 구분"""
        cfg = P.Config(horizon=12)
        run = P.GraphedRollout(cfg, "cuda")
        u = torch.full((8, cfg.horizon, 2), .15, device="cuda")
        init = torch.tensor([.12, 6., 0.], device="cuda")
        for second in (False, True):
            s0 = torch.tensor([0., 0., 0., .35] + ([-.23] if second else []), device="cuda")
            for model, tail in [(P.R.RigModel.raised(), 6.), (P.R.RigModel.tag_axle_lowered(), 8.)]:
                if second:
                    model = dataclasses.replace(model, second_offset_m=1., second_wheelbase_m=tail)
                dims = torch.tensor(model.dimensions(), device="cuda")
                actual = run(model, s0, init, u, True, dims)[0]
                expected = P.rollout(cfg, model, s0, init, u, True)[0]
                torch.testing.assert_close(actual, expected)

    def test_delay_lag_and_rate_limit(self):
        # dt 0.1, lag 0.4 s (0.25 per step), steering held one step. A rate request of 10 rad/s is cut to
        # 0.83 x 0.707 = 0.58681 rad/s: front angle 0 after step 1, 0.058681 after step 2. Acceleration
        # request 1 from 0: a1 = 0.25, a2 = 0.25 + 0.75 x 0.25 = 0.4375; v1 = 0.025, v2 = 0.06875.
        """조향과 가속 응답의 지연 및 변화율 제한"""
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
        """정차 후 가속이 시작되기 전까지 역방향 이동 방지"""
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
        # 45 - 19 = 26 (none). The first covered frame there is 19. On CUDA the Triton kernels as well.
        """예측 시점 전후의 점유 시간 여유 적용"""
        f = np.arange(81)
        cen = np.stack([np.full(81, 50.0), -20.0 + f], 1)[None]
        yaw = np.full((1, 81), math.pi / 2)
        builds = [("cpu", None)] + ([("cuda", W.raster_buffers("cuda", 81))] if torch.cuda.is_available() else [])
        for device, buffers in builds:
            with self.subTest(device=device):
                r = W.build_raster(cen, yaw, np.array([[2.0, 1.0]]), np.array([True]), 0.1, 0.0, device, buffers=buffers)
                p = torch.tensor([50.25, 0.25], device=device)
                val = {k: int(r.at(p, torch.tensor(k, device=device))) for k in (7, 8, 18, 19, 22, 23, 30, 45)}
                self.assertEqual([val[k] & 1 for k in (18, 19, 22, 23)], [0, 1, 1, 0])
                self.assertEqual([(val[k] >> 1) & 1 for k in (7, 8, 30, 45)], [0, 1, 1, 0])
                self.assertEqual(int(r.first_at(p)), 19)


def bend_scene():
    """A lane along x from 0 to 50 m, then 25 points 2 m apart at 45 degrees. A car 4 m beside its 45-degree
    part, 19 m before the bend, driving the other way (heading 225 degrees) at 10 m/s: its own lane is not in
    the scene (the game's scene holds the followed carriageway only)."""
    c = math.cos(math.pi / 4)
    pts = [[float(x), 0.0] for x in range(0, 52, 2)] + [[50.0 + 2 * k * c, 2 * k * c] for k in range(1, 26)]
    q = (50.0 + 19 * c, 19 * c)
    car = [q[0] + 4 * c, q[1] - 4 * c, -3 * math.pi / 4, 10.0, 4.6, 1.9, 0.0, 0, 7]
    return {"lanes": [{"pts": pts, "width_m": 3.5, "kind": "road", "rel": 0}], "objects": [car]}


class Oncoming(unittest.TestCase):
    def test_follows_the_lane_beside_it_the_other_way(self):
        # The lane nearest the car runs the other way: the car keeps 4 m to its left along it reversed. At 3 s
        # it is 30 m on, 11 m past the bend along -x: (39, -4), heading pi. Straight on its heading it would be
        # at (66.26 - 21.21, 10.61 - 21.21) = (45.05, -10.61), across the lane.
        """반대 방향 차량이 맞은편 차로를 따라 이동"""
        times = np.arange(0, 81) * 0.1
        cen, yaw, _, _, _ = W.predict_objects(bend_scene(), times)
        self.assertEqual(cen.shape[0], 1)
        np.testing.assert_allclose(cen[0, 30], [39.0, -4.0], atol=1e-6)
        self.assertAlmostEqual(abs(float(yaw[0, 30])), math.pi, places=6)
        if NV.load() is not None:
            _, (cen_n, yaw_n, _, _, _) = NV.Native(NV.load()).prepare(bend_scene(), times)
            np.testing.assert_allclose(cen_n, cen, atol=1e-9)
            np.testing.assert_allclose(np.cos(yaw_n), np.cos(yaw), atol=1e-9)

    def test_directional_junction_requires_a_forward_match(self):
        """교차로에서 진행 방향과 맞는 연결 차로 선택"""
        times = np.arange(31) * 0.1
        sc = bend_scene()
        sc["lanes"][0]["kind"] = "junction"
        row = sc["objects"][0]
        straight = np.array(row[:2]) + 30 * np.array([math.cos(row[2]), math.sin(row[2])])
        cen, _, _, _, _ = W.predict_objects(sc, times)
        np.testing.assert_allclose(cen[0, -1], straight, atol=1e-9)
        if NV.load() is not None:
            _, (cen_n, _, _, _, _) = NV.Native(NV.load()).prepare(sc, times)
            np.testing.assert_allclose(cen_n, cen, atol=1e-9)

        # The published road now runs in this vehicle's direction into the legal junction curve.
        # Start on that road before the junction and keep the directed successor.
        points = sc["lanes"][0]["pts"][::-1]
        sc["lanes"] = [{"pts": points[:26], "kind": "road"}, {"pts": points[25:], "kind": "junction"}]
        row[0] -= 4 * math.cos(math.pi / 4)
        row[1] += 4 * math.cos(math.pi / 4)
        cen, _, _, _, _ = W.predict_objects(sc, times)
        np.testing.assert_allclose(cen[0, -1], [39.0, 0.0], atol=1e-9)
        if NV.load() is not None:
            _, (cen_n, _, _, _, _) = NV.Native(NV.load()).prepare(sc, times)
            np.testing.assert_allclose(cen_n, cen, atol=1e-9)


class LaneKept(unittest.TestCase):
    def test_match_keeps_its_offset_when_the_unmapped_tangent_crosses(self):
        # The faster vehicle moved onto the lane beside us. Its projected straight extension only
        # crosses the route after that lane's coverage ends and the route bends left.
        """지도 밖 연장선과 교차해도 기존 횡편차 유지"""
        sc = straight_scene(objects=[[-20., 3.6, 0., 40., 4., 2., 0., 0, 7]],
                            objects_past={"7": [[-1., -60., 5.5, 0.], [-.5, -40., 4.2, 0.]]})
        sc["route"] = [[x, max(0.0, x - 150) * 0.15] for x in range(-20, 252, 2)]
        sc["ego"].update(v=23., trailer={})
        mp = P.RoadMppi(P.Config(samples=32, native=0), device="cpu", graph=False)
        world = mp.world(sc)
        np.testing.assert_allclose(world["d_o"].cpu().numpy(), 3.6, atol=0.05)

    def test_fast_cut_in_keeps_lateral_motion(self):
        # A vehicle between the lane centres has moved 2 m toward our lane in the last second.
        # The lateral extrapolation reaches it before the horizon even though an unconstrained
        # endpoint at 8 s would already be outside the opposite boundary.
        """빠르게 끼어드는 차량의 횡방향 움직임 보존"""
        sc = straight_scene(objects=[[20., 2.3, -0.2, 10., 4., 2., 0., 0, 7]],
                            objects_past={"7": [[-1., 10., 4.3, -0.2], [-.5, 15., 3.3, -0.2]]})
        sc["lanes"] = sc["lanes"][:2]
        for i, lane in enumerate(sc["lanes"]):
            lane["width_m"] = 4.5
            lane["pts"] = [[x, 4.5 * i] for x, _ in lane["pts"]]
        sc["ego"]["trailer"] = {}
        mp = P.RoadMppi(P.Config(samples=32, native=0), device="cpu", graph=False)
        world = mp.world(sc)
        np.testing.assert_allclose(world["d_o"][0, :11].cpu().numpy(), np.linspace(2.3, 0.3, 11), atol=0.05)

    def test_object_stays_on_the_lane_it_was_on(self):
        # Two lanes from the origin: A along x, B along y = 0.1 x (to (40, 4)). A car at (20, 0.9) heading
        # 0.05 is 0.9 m from A and |2 - 0.9| / sqrt(1.01) = 1.0945 m from B: alone it takes A. Matched to B in the
        # last scene (its projection there and B's end, in the world of a pose turned a quarter, at (100, 50)),
        # it stays on B while within B's half width 1.75 m: at 4 s, 20 m on, it is near B's end (40, 4) less its
        # 1.0945 m offset, y about 2.9; on A it would keep y 0.9.
        """같은 물체의 차로 연결이 매 시점 바뀌지 않도록 유지"""
        pose = [100.0, 50.0, math.pi / 2]
        lanes = [{"pts": [[float(x), 0.0] for x in range(0, 42, 2)], "width_m": 3.5},
                 {"pts": [[float(x), 0.1 * x] for x in range(0, 42, 2)], "width_m": 3.5}]
        car = [20.0, 0.9, 0.05, 5.0, 4.6, 1.9, 0.0, 0, 7]
        sc = {"lanes": lanes, "objects": [car], "pose": pose}
        times = np.arange(0, 81) * 0.1
        u = (20.0 + 0.1 * 0.9) / 1.01
        memory = {7: W.to_world(pose, [[u, 0.1 * u], [40.0, 4.0]])}
        keep = W.lane_keep(sc, memory)
        self.assertEqual(keep, [(1, 1.75)])
        free, _, _, _, _ = W.predict_objects(sc, times)
        self.assertAlmostEqual(float(free[0, 40, 1]), 0.9, places=6)
        matched = []
        cen, _, _, _, _ = W.predict_objects(sc, times, keep=keep, matched=matched)
        self.assertGreater(float(cen[0, 40, 1]), 2.5)
        self.assertEqual(matched[0][0], 1)
        np.testing.assert_allclose(W.lane_memory(sc, matched)[7], memory[7], atol=1e-9)
        if NV.load() is not None:
            got = []
            _, (cen_n, _, _, _, _) = NV.Native(NV.load()).prepare(sc, times, keep, got)
            np.testing.assert_allclose(cen_n, cen, atol=1e-9)
            self.assertEqual(got[0][0], 1)
            np.testing.assert_allclose(got[0][1], matched[0][1], atol=1e-9)


    def test_past_a_lane_end_it_goes_on(self):
        # A lane along x from 0 to 20 with nothing after it. A car at 10 m/s 0.3 m past its end projects onto the
        # end (within the 0.5 m join tolerance) and one 1 m past it matches nothing; neither stands at the end:
        # both go on along x, 10 m in 1 s.
        """차로가 끝난 뒤에도 차량의 이동을 연장"""
        lanes = [{"pts": [[float(x), 0.0] for x in range(0, 22, 2)], "width_m": 3.5}]
        times = np.arange(0, 81) * 0.1
        for x0 in (20.3, 21.0):
            sc = {"lanes": lanes, "objects": [[x0, 0.0, 0.0, 10.0, 4.6, 1.9, 0.0, 0, 7]]}
            cen, _, _, _, _ = W.predict_objects(sc, times)
            np.testing.assert_allclose(cen[0, 10], [x0 + 10.0, 0.0], atol=1e-9)
            if NV.load() is not None:
                _, (cen_n, _, _, _, _) = NV.Native(NV.load()).prepare(sc, times)
                np.testing.assert_allclose(cen_n, cen, atol=1e-9)


class LateralRate(unittest.TestCase):
    def test_fit_less_its_error(self):
        # Offsets 5.0, 4.9, 4.6 m at -1, -0.5, 0 s beside a path along x. Least squares: slope -0.4 m/s,
        # residuals -1/30, 2/30, -1/30, so a standard error sqrt((6/900) / 1 / 0.5) = 0.11547: the supported rate
        # -(0.4 - 0.11547) = -0.28453. Offsets 5.0, 4.6, 4.9 (slope -0.1, error 0.3): 0. One past point (5.0 at
        # -1 s, 4.6 now): the slope through both, -0.4.
        """횡속도 추정에서 궤적 적합 오차 반영"""
        route = [[float(x), 0.0] for x in range(-40, 202, 2)]
        row = [20.0, 4.6, 0.0, 10.0, 4.6, 1.9, 0.0, 0, 7]

        def rate(ys, now):
            past = [[dt, 10.0 + 10 * (1 + dt), y, 0.0, 10.0] for dt, y in ys]
            return W.lateral_rate({"route": route, "objects_past": {"7": past}}, row[:1] + [now] + row[2:])

        self.assertAlmostEqual(rate([(-1.0, 5.0), (-0.5, 4.9)], 4.6), -0.28453, places=4)
        self.assertAlmostEqual(rate([(-1.0, 5.0), (-0.5, 4.6)], 4.9), 0.0, places=9)
        self.assertAlmostEqual(rate([(-1.0, 5.0)], 4.6), -0.4, places=6)

    def test_curve_behind_the_route(self):
        # A left curve of radius 60 m about (0, 60) through the truck at (0, 0) heading +x; the route line starts
        # 20 m behind the truck along the arc and the followed lane (rel 0) in two pieces from 100 m behind, points
        # 0.5 m apart along the arc (chord sagitta 0.25 / 480 = 0.0005 m). A car on the lane 3.5 m inside (radius 56.5)
        # at arc -15 m of the path now, 20 m/s along its lane: 0.5 s and 1 s ago at path arcs -15 - 10 x 60 / 56.5
        # = -25.62 and -36.24, Δ = 5.62 and 16.24 m behind the route line's start. Its offset is 3.5 m all the while:
        # rate 0. The route's first segment led on straight measures 60 - 56.5 cos(Δ / 60) + Δ / 60 there, 3.84
        # and 5.83 m.
        # Offsets 3.5, 3.0, 2.5 m at -1, -0.5, 0 s: slope -1.0 m/s with no residual, so rate -1.0. The chords move
        # each offset by at most the sagitta: the slope by at most 0.001 m/s, its error by at most 0.0013.
        """경로 뒤쪽 곡률을 차량의 횡이동과 구별"""
        r = 60.0

        def at(arc, d):
            phi = arc / r
            return [(r - d) * math.sin(phi), r - (r - d) * math.cos(phi)]

        route = [at(s, 0.0) for s in np.arange(-20.0, 150.0, 0.5)]
        lanes = [{"rel": 0, "pts": [at(s, 0.0) for s in np.arange(-100.0, -49.9, 0.5)]},
                 {"rel": 0, "pts": [at(s, 0.0) for s in np.arange(-50.0, 30.1, 0.5)]},
                 {"rel": 1, "pts": [at(s, 3.5) for s in np.arange(-100.0, 30.1, 0.5)]}]
        now = -15.0
        back = [now - 10.0 * r / (r - 3.5), now - 20.0 * r / (r - 3.5)]

        def rate(offsets, with_lanes=True):
            past = [[dt] + at(s, o) + [0.0, 20.0] for dt, s, o in zip((-0.5, -1.0), back, offsets[1:])]
            sc = {"route": route, "lanes": lanes if with_lanes else [], "objects_past": {"7": past}}
            return W.lateral_rate(sc, at(now, offsets[0]) + [now / r, 20.0, 4.6, 1.9, 0.0, 0, 7])

        self.assertAlmostEqual(rate([3.5, 3.5, 3.5]), 0.0, delta=0.0025)
        self.assertAlmostEqual(rate([2.5, 3.0, 3.5]), -1.0, delta=0.0025)
        # Without the lane behind the route line, positions behind its start are not measured: no rate.
        self.assertEqual(rate([2.5, 3.0, 3.5], with_lanes=False), 0.0)

        # Measured on its own lane (rel 1, 3.5 m inside, concentric: its offset there is 3.5 - o), with no lane
        # of rel 0 in the scene: 0 keeping it; -1.0 m/s for offsets 2.5, 3.0, 3.5 (own -1.0, -0.5, 0).
        def own(offsets):
            past = [[dt] + at(s, o) + [0.0, 20.0] for dt, s, o in zip((-0.5, -1.0), back, offsets[1:])]
            sc = {"route": route, "lanes": [lanes[2]], "objects_past": {"7": past}}
            return W.lateral_rate(sc, at(now, offsets[0]) + [now / r, 20.0, 4.6, 1.9, 0.0, 0, 7], (0, None))

        self.assertAlmostEqual(own([3.5, 3.5, 3.5]), 0.0, delta=0.0025)
        self.assertAlmostEqual(own([2.5, 3.0, 3.5]), -1.0, delta=0.0025)

    def test_merging_lane(self):
        # The truck's lane along y = 0 (route from x = -20). A lane from another road comes in from (-100, 10) to
        # (-50, 1.75), then a piece from there to (0, 0) where it meets the truck's lane; a second lane ends at
        # (-50, 1.75) too, straight in line with the last piece from (-100, 3.5) (turn 0 against the first's 7.37
        # deg). A car on the first lane at 20 m/s, now 5 m along the last piece's x (x = -45), so 0.5 s and 1 s ago
        # 10 and 20 m back along its lane, on the first piece. On its lane its offset is 0: rate 0, whichever
        # piece is straightest.
        """합류하는 차로의 기하와 차량 횡속도 분리"""
        def along(p, q, back):
            p, q = np.asarray(p, float), np.asarray(q, float)
            return list(q + (p - q) / np.hypot(*(p - q)) * back)

        def piece(p, q):
            n = int(round(np.hypot(*np.subtract(q, p)) / 0.5))
            return [list(np.asarray(p, float) + (np.subtract(q, p)) * i / n) for i in range(n + 1)]

        join, end = (-50.0, 1.75), (0.0, 0.0)
        last = piece(join, end)
        came = piece((-100.0, 10.0), join)
        straight = piece((-100.0, 3.5), join)
        truck = [[float(x), 0.0] for x in range(-200, 201, 2)]
        lanes = [{"rel": 0, "pts": truck}, {"rel": None, "pts": straight}, {"rel": None, "pts": came}, {"rel": None, "pts": last}]
        now = [-45.0, 1.75 * 45.0 / 50.0]
        in_last = float(np.hypot(*np.subtract(now, join)))
        past = [[-0.5] + along((-100.0, 10.0), join, 10.0 - in_last) + [0.0, 20.0],
                [-1.0] + along((-100.0, 10.0), join, 20.0 - in_last) + [0.0, 20.0]]
        sc = {"route": [[float(x), 0.0] for x in range(-20, 201, 2)], "lanes": lanes, "objects_past": {"7": past}}
        row = now + [math.atan2(-1.75, 50.0), 20.0, 4.6, 1.9, 0.0, 0, 7]
        self.assertAlmostEqual(W.lateral_rate(sc, row, (3, None)), 0.0, places=9)
        # Measured on the truck's lane (no match) it closes in faster than the last piece's 20 x 1.75 / 50.03 =
        # 0.70 m/s.
        self.assertLess(W.lateral_rate(sc, row), -0.70)

    def test_lane_change_on_its_lane(self):
        # Lanes along y = 0 and y = 3.5 (x from -100); a car matched on the first now at y = 1.0 that was at 3.0
        # and 2.0 at -1 and -0.5 s (x -30, -20, -10 now): offsets 3.0, 2.0, 1.0 on its lane, slope -2.0 m/s with
        # no residual.
        """차로 안에서 시작한 차로 변경의 횡속도 검출"""
        lanes = [{"rel": 0, "pts": [[float(x), 0.0] for x in range(-100, 101, 2)]},
                 {"rel": 1, "pts": [[float(x), 3.5] for x in range(-100, 101, 2)]}]
        past = [[-1.0, -30.0, 3.0, 0.0, 20.0], [-0.5, -20.0, 2.0, 0.0, 20.0]]
        sc = {"route": [[float(x), 0.0] for x in range(-20, 201, 2)], "lanes": lanes, "objects_past": {"7": past}}
        self.assertAlmostEqual(W.lateral_rate(sc, [-10.0, 1.0, 0.0, 20.0, 4.6, 1.9, 0.0, 0, 7], (0, None)), -2.0, places=9)


class Lines(unittest.TestCase):
    def test_light_and_route_end(self):
        # An active stop at 30 m (light token 30.2 m, within 0.5 m): one line at
        # s_front0 + 30.2 until SignalStop releases it, independent of the countdown. The route
        # line ending 100 m ahead of a 200 m reach: a stop line at 100 + 5.2 - 4 = 101.2.
        """신호 정지선과 경로 종점을 각각 반영"""
        sc = {"stop": {"reason": 1, "distance_m": 30.0}, "lights": [[30.2, 2, 5.0]]}
        out = W.stop_lines(sc, 5.2, 100.0, 200.0)
        self.assertEqual(len(out), 2)
        self.assertAlmostEqual(out[0].s, 35.4)
        self.assertEqual(out[0].windows, [(0.0, math.inf, "red")])
        self.assertEqual(W.stop_lines({**sc, "lights": [[30.2, 4, 0.4]]}, 5.2, 100.0, 200.0)[0].windows, out[0].windows)
        # Without a stop command the forecast still applies. A green without a countdown is open.
        self.assertEqual(W.stop_lines({"lights": sc["lights"]}, 5.2, 200., 200.)[0].windows, [(0.0, 6.0, "red")])
        self.assertEqual(W.stop_lines({"lights": [[30.2, 8, -1.]]}, 5.2, 200., 200.), [])
        self.assertTrue(out[0].stopped_for)
        self.assertEqual(out[1].kind, "route_end")
        self.assertAlmostEqual(out[1].s, 101.2)


class Choice(unittest.TestCase):
    def test_hysteresis(self):
        # Kept branch 0 at 100: margin max(30, 0.1 x 100) = 30. 95 does not beat it, 60 does (< 70).
        """비용 차이가 작을 때 이전 경로 선택 유지"""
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
        """이전 계획에 이어지는 초기 제어 입력 구성"""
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
        """샘플 예산을 제안 방식별로 배분"""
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
        """실제 생성된 샘플의 출처와 할당량 일치"""
        cfg = P.Config(samples=200)
        mp = P.RoadMppi(cfg, device="cpu", providers=[P.NominalProvider(0.25), P.GeometricProvider(0.25), Dummy(10.0)], graph=False)
        sc = straight_scene()
        mp.solve(sc)
        self.assertEqual(mp.last_alloc, {"nominal": 0, "geometric": 50, "dummy": 150})
        self.assertEqual(mp.last_source.count("dummy"), 150)
        mp.solve(straight_scene(t=10.1))
        self.assertEqual(mp.last_alloc, {"nominal": 50, "geometric": 50, "dummy": 100})
        self.assertEqual(mp.last_source.count("nominal"), 50)


class NullNumbers(unittest.TestCase):
    """A producer's NaN arrives as JSON null (the game's vehicle state while paused: speed, acceleration
    and yaw rate NaN)."""

    def null_scene(self):
        sc = straight_scene()
        sc["ego"].update(v=None, a=None, yaw_rate=None, steer=None, set_speed=None)
        sc["ego"]["trailer"]["c_m"] = None
        sc["objects"] = [[30.0, 0.0, 0.0, None, 4.5, 1.8, 0.0, 0, 1], [40.0, 3.5, 0.0, 8.0, 4.5, 1.8, None, 0, 2]]
        sc["lights"] = [[None, 2, 4.0], [60.0, 2, None]]
        sc["junctions"] = [{"d_m": 50.0, "turn": "straight", "conflicts": [[None, 50.0, 0.0, 1, 3], [55.0, 55.0, 0.0, 1, 3]]}]
        sc["stop"] = {"reason": 0, "distance_m": None}
        return sc

    def test_finite_scene(self):
        """누락되거나 유한하지 않은 관측값의 대체 처리"""
        S = P.SC.S
        out = S.finite_scene(self.null_scene())
        # The null ego fields are left out (the readers' defaults), the rest kept.
        self.assertNotIn("v", out["ego"])
        self.assertNotIn("set_speed", out["ego"])
        self.assertEqual(out["ego"]["hitch"], 0.0)
        self.assertNotIn("c_m", out["ego"]["trailer"])
        self.assertEqual(out["ego"]["trailer"]["l2_m"], 7.937)
        # The object without a speed is left out; the other's null acceleration reads 0.
        self.assertEqual(out["objects"], [[40.0, 3.5, 0.0, 8.0, 4.5, 1.8, 0.0, 0, 2]])
        # The light without its distance is left out; the other's null time reads -1.
        self.assertEqual(out["lights"], [[60.0, 2, -1]])
        self.assertEqual(out["junctions"][0]["conflicts"], [[55.0, 55.0, 0.0, 1, 3]])
        self.assertEqual(out["stop"], {"reason": 0})

    def test_solve_with_nulls(self):
        """결측값이 포함된 장면에서도 유한한 가속 명령 산출"""
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        ans = mp.solve(self.null_scene())
        u = ans["controls"]
        self.assertTrue(len(u["accel"]) > 0)
        self.assertTrue(all(math.isfinite(x) for x in u["accel"] + u["steer"]))


class Branches(unittest.TestCase):
    def branches(self, **extra):
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        sc = straight_scene(**extra)
        mp.trailer_length = 13.6
        w = mp.world(sc)
        return {f"{b.lateral}/{b.longitudinal}": b.line for b in mp.branches(sc, w)}

    def test_stop_behind_a_standing_lead(self):
        # The truck standing; a car 4.6 m long standing at (30, 0) on the lane: the lane's stop branch stops the front
        # 5 m (the ACC's standstill gap) behind its rear, 30 - 2.3 - 5 = 22.7 from the axle. The same car in the lane
        # on the left (y 3.5), or driving at 8 m/s: no stop branch.
        """정차 중인 앞차 뒤에 정지 후보 생성"""
        car = lambda y, v: [[30.0, y, 0.0, v, 4.6, 1.9, 0.0, 0, 7]]
        ego = {"v": 0.0, "a": 0.0, "steer": 0.0, "hitch": 0.0, "set_speed": 15.0, "speed_limit": -1.0,
               "trailer": {"c_m": 0.513, "l2_m": 7.937, "length_m": 13.6}}
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.trailer_length = 13.6
        sc = straight_scene(objects=car(0.0, 0.0), ego=ego)
        stop = [b for b in mp.branches(sc, mp.world(sc)) if b.lateral == "lane" and b.longitudinal == "stop"]
        self.assertEqual(len(stop), 1)
        self.assertAlmostEqual(stop[0].line, 22.7, delta=0.05)
        self.assertEqual(stop[0].line_by, "lead")
        self.assertNotIn("lane/stop", self.branches(objects=car(3.5, 0.0), ego=ego))
        self.assertNotIn("lane/stop", self.branches(objects=car(0.0, 8.0), ego=ego))

    def test_yield_needs_a_crossing_hypothesis(self):
        # A conflict point 40 m ahead on the lane (x 40, y 0). Nothing crossing: no yield branch. A car at
        # (40, -20) heading north at 5 m/s reaches it at 4 s: yield, the front 3 m short of the point:
        # axle s 0 + 40 - 3 = 37. The same car heading south never comes near: no yield.
        """교차하는 경로가 있을 때만 양보 후보 생성"""
        junction = [{"d_m": 35.0, "turn": "straight", "conflicts": [[40.0, 40.0, 0.0, 0, 1]]}]
        self.assertNotIn("lane/yield", self.branches(junctions=junction))
        north = [[40.0, -20.0, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
        got = self.branches(junctions=junction, objects=north)
        self.assertAlmostEqual(got["lane/yield"], 37.0, delta=0.05)
        south = [[40.0, -20.0, -math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
        self.assertNotIn("lane/yield", self.branches(junctions=junction, objects=south))

    def test_yield_needs_the_times_to_meet(self):
        # The truck at 10 m/s, up 1 m/s^2 toward 15: v = 10 + t, s = 10 t + t^2 / 2. Its front reaches 6 m
        # before the point (axle 40 - 5.2 - 6 = 28.8 m) at 2.55 s; its rear (0.513 + 13.6 - 1.2 = 12.913 m behind the
        # axle) leaves 6 m past it (58.9 m) at 4.76 s. A car heading north at 5 m/s from (40, -45) is within 6 m
        # of the point from 7.8 s on; the C9 margin there is 1 + 0.2 x 7.8 = 2.56 s, so its window opens at 5.24 s,
        # after the truck has left: no yield, though it comes within 6 m of the point inside the horizon.
        """교차 지점 도착 시간이 겹치는 경우에만 양보"""
        junction = [{"d_m": 35.0, "turn": "straight", "conflicts": [[40.0, 40.0, 0.0, 0, 1]]}]
        late = [[40.0, -45.0, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
        self.assertNotIn("lane/yield", self.branches(junctions=junction, objects=late))

    def test_near_window_past_the_horizon(self):
        # Along x at 10 m/s for 8 s. Point (65, 0): within 6 m from x 59 to 71, 5.9 s to 7.1 s. Point (85, 3): 3 m
        # aside, within 6 m for x within sqrt(36 - 9) = 5.196 of 85: in at the 8 s frame (x 80, 5.83 m), out at
        # 8 + (5 + 5.196) / 10 = 9.0196 s. Point (95, 0): from x 89 to 101, 8.9 s to 10.1 s. Point (95, 7): never.
        """예측 구간 밖의 근접 시간대 추정"""
        times = np.arange(0, 81) * 0.1
        cen = np.stack([10.0 * times, np.zeros(81)], -1)[None]
        got = [P.near_window(cen, times, p, 6.0) for p in ((65.0, 0.0), (85.0, 3.0), (95.0, 0.0), (95.0, 7.0))]
        np.testing.assert_allclose([[a[0], b[0]] for a, b in got[:3]], [[5.9, 7.1], [8.0, 9.0196], [8.9, 10.1]], atol=1e-3)
        self.assertTrue(math.isinf(got[3][0][0]))

    def test_yield_to_a_car_reaching_the_point_past_the_horizon(self):
        # The truck standing, its reference up 1 m/s^2: its front reaches 6 m before the point (axle 28.8 m) at
        # sqrt(2 x 28.8) = 7.59 s, its rear leaves 6 m past it (58.9 m) at 10.85 s. A car north at 5 m/s from
        # (40, -45) is within 6 m of the point from 7.8 s; from (40, -52) only from 9.2 s, past the 8 s horizon. The
        # times meet for both (C9 margins 2.56 s and 2.84 s), the car's flow has priority: the same yield line,
        # 40 - 3 = 37, for both.
        """예측 구간 이후에 교차로에 도착할 차량에도 양보"""
        junction = [{"d_m": 35.0, "turn": "straight", "conflicts": [[40.0, 40.0, 0.0, 0, 1]]}]
        ego = {"v": 0.0, "a": 0.0, "steer": 0.0, "hitch": 0.0, "set_speed": 15.0, "speed_limit": -1.0,
               "trailer": {"c_m": 0.513, "l2_m": 7.937, "length_m": 13.6}}
        for y in (-45.0, -52.0):
            car = [[40.0, y, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
            self.assertAlmostEqual(self.branches(junctions=junction, objects=car, ego=ego)["lane/yield"], 37.0, delta=0.05)

    def test_no_yield_to_a_lower_flow_that_can_stop(self):
        # The truck's flow has priority 1 over the car's 0. The car (40, -20) at 5 m/s is within 6 m of the
        # point from 2.8 s: stopping there asks 5 / (2 x 2.8) = 0.9 m/s^2, under 2.5: it yields, no yield branch.
        """정지 가능한 후순위 차량 때문에 불필요하게 양보하지 않음"""
        junction = [{"d_m": 35.0, "turn": "straight", "conflicts": [[40.0, 40.0, 0.0, 1, 0]]}]
        north = [[40.0, -20.0, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
        self.assertNotIn("lane/yield", self.branches(junctions=junction, objects=north))

    def test_stop_branch_for_amber_and_coming_red(self):
        # A light 40 m ahead of the front (s_front0 = 5.2): amber now (red in 2 s) or green turning amber in
        # 3 s gives a stop branch whose front target is 5.2 + 40 - 2 (stop margin) = 43.2; green for 20 s
        # (amber after the 8 s horizon) gives none.
        """황색 신호와 곧 적색으로 바뀌는 신호에 정지 후보 생성"""
        self.assertAlmostEqual(self.branches(lights=[[40.0, 1, 2.0]])["lane/stop"], 43.2, delta=0.05)
        self.assertAlmostEqual(self.branches(lights=[[40.0, 8, 3.0]])["lane/stop"], 43.2, delta=0.05)
        self.assertNotIn("lane/stop", self.branches(lights=[[40.0, 8, 20.0]]))


class _CostCases:

    def terms(self, xs, speeds, v0=0.0, branch="lane/go", lane_change=None, request=True, **extra):
        """Per-term sums for samples moving straight along the lane: axle x [K, 80] and speeds [K, 80]; request:
        Config.side_on_request."""
        mp = P.RoadMppi(P.Config(samples=64, side_on_request=int(request)), device=self.device, graph=False)
        sc = straight_scene(**extra)
        sc["ego"]["v"] = v0
        if lane_change:
            sc["ego"]["lane_change"] = lane_change
        mp.trailer_length = 13.6
        mp.rear_reach = mp.m.hitch_offset_m + 13.6 - P.SC.TRAILER_FRONT_M
        w = mp.world(sc)
        br = mp.branches(sc, w)
        x = torch.as_tensor(np.asarray(xs, dtype=np.float32), device=self.device)
        k = x.shape[0]
        states = torch.stack((x, torch.zeros_like(x), torch.zeros_like(x), torch.zeros_like(x)), -1)
        speed = torch.as_tensor(np.asarray(speeds, dtype=np.float32), device=self.device)
        zero = torch.zeros_like(x)
        names = [f"{b.lateral}/{b.longitudinal}" for b in br]
        branch_of = torch.full((k,), names.index(branch), dtype=torch.long, device=self.device)
        return {key: v.cpu() for key, v in mp.costs(w, sc, states, speed, zero, zero, torch.zeros((k, 80, 2), device=self.device), branch_of, br)[1].items()}

    def test_speed_reference_ramp(self):
        # From standstill, v_ref 15 on the straight: the reference at t = 0.1 k is min(15, 1.0 x 0.1 k), so
        # standing costs 0.3 x sum_k (0.1 k)^2 = 0.3 x 0.01 x 80 x 81 x 161 / 6 = 521.64 and speeding up at
        # 1 m/s^2 nothing.
        """제한속도가 바뀌는 구간에서 기준 속도 초과 비용 확인"""
        t = 0.1 * np.arange(1, 81)
        x_ramp = 0.5 * t ** 2
        got = self.terms([np.zeros(80), x_ramp], [np.zeros(80), t])["speed"]
        self.assertAlmostEqual(float(got[0]), 521.64, delta=0.05)
        self.assertAlmostEqual(float(got[1]), 0.0, delta=1e-3)

    def test_followers_have_no_occupancy(self):
        # Standing truck. A car 30 m behind in its lane at 10 m/s would run into the trailer within 3 s:
        # no object cost. A car crossing at x 0 from 20 m south at 5 m/s reaches the truck at 4 s: hits
        # (3000 per step).
        """자차를 추종하는 뒤차에 중복 점유 비용을 부과하지 않음"""
        stand = [np.zeros(80)]
        behind = [[-30.0, 0.0, 0.0, 10.0, 4.6, 1.9, 0.0, 0, 7]]
        self.assertEqual(float(self.terms(stand, [np.zeros(80)], objects=behind)["objects"][0]), 0.0)
        across = [[0.0, -20.0, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
        self.assertGreaterEqual(float(self.terms(stand, [np.zeros(80)], objects=across)["objects"][0]), 3000.0)

    def test_joining_behind_is_a_follower(self):
        # A side road (-50 + 30 u, -25 (1 - u)^2) joins the lane at (-20, 0) heading along it (59 deg at its
        # start). A car on it at 8 m/s enters the lane (|y| < 1.75: u > 0.735) at about x -28, behind the standing truck's
        # axle, heading its way, and then runs through the trailer (x -14 to 0) from 6 s on: no object cost.
        """뒤에서 합류하는 차량을 추종 차량으로 분류"""
        u = np.linspace(0.0, 1.0, 16)
        side = {"pts": [[-50 + 30 * a, -25 * (1 - a) ** 2] for a in u], "width_m": 3.5, "kind": "road", "rel": None}
        join = {"pts": [[x, 0.0] for x in range(-20, 152, 2)], "width_m": 3.5, "kind": "road", "rel": 0}
        lanes = straight_scene()["lanes"] + [side, join]
        car = [[-50.0, -25.0, math.atan2(50, 30), 8.0, 4.6, 1.9, 0.0, 0, 7]]
        got = self.terms([np.zeros(80)], [np.zeros(80)], objects=car, lanes=lanes)["objects"]
        self.assertEqual(float(got[0]), 0.0)

    def test_merging_from_afar_has_no_crossing_margin(self):
        # The truck at 10 m/s. A car no lane takes, 20 m to the left at x -35, at 34 m/s heading -15 deg (no past:
        # it goes straight): its centre crosses y 0 after 20 / sin 15 = 77.27 m, at 2.27 s and x 39.64, heading the
        # path's way there. The truck's front (axle + 5.2 m) reaches x 39.64 at 3.44 s, when the car is at
        # y 20 - 34 sin 15 x 3.44 = -10.3: no object cost. Counted as crossing, the cells it crossed would stay
        # within the C9 margin 1 + 0.2 x 2.27 = 1.45 s, to 3.73 s, and the truck pays the margin cost there. The same
        # crossing point and time from heading -60 deg (from (1.0, 66.9)) is crossing: margin cost, no exact hit.
        """멀리서 합류하는 차량에 교차 충돌 여유를 적용하지 않음"""
        t = 0.1 * np.arange(1, 81)
        drive = [10.0 * t], [np.full(80, 10.0)]
        merge = [[-35.0, 20.0, math.radians(-15.0), 34.0, 4.6, 1.9, 0.0, 0, 7]]
        self.assertEqual(float(self.terms(*drive, v0=10.0, objects=merge)["objects"][0]), 0.0)
        steep = [[39.64 - 77.27 * math.cos(math.radians(60.0)), 77.27 * math.sin(math.radians(60.0)), math.radians(-60.0), 34.0, 4.6, 1.9, 0.0, 0, 7]]
        got = float(self.terms(*drive, v0=10.0, objects=steep)["objects"][0])
        self.assertGreater(got, 0.0)
        self.assertLess(got, P.Config().w_hit)

    def test_standing_first(self):
        # A stop sign 30 m ahead, the truck standing (stop branch, from the first step, frame 1). A car
        # crossing at x 0 at 5 m/s from 20 m south reaches the rig's circles (its half length 2.3 + about
        # 1.45 m grown) at about (20 - 3.75) / 5 = 3.25 s, later than 0.1 s + C9 margin 1.02 s: the truck
        # stood there first, no object cost; the go branch's standing sample still hits. From 8 m south it
        # arrives at about 0.85 s, within the margin: it hits.
        """앞차가 정지해 있을 때 충돌 비용 반영"""
        stand, still = [np.zeros(80)], [np.zeros(80)]
        sign = {"reason": 5, "distance_m": 30.0}
        far = [[0.0, -20.0, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
        near = [[0.0, -8.0, math.pi / 2, 5.0, 4.6, 1.9, 0.0, 0, 7]]
        self.assertEqual(float(self.terms(stand, still, branch="lane/stop", objects=far, stop=sign)["objects"][0]), 0.0)
        self.assertGreaterEqual(float(self.terms(stand, still, branch="lane/go", objects=far, stop=sign)["objects"][0]), 3000.0)
        self.assertGreaterEqual(float(self.terms(stand, still, branch="lane/stop", objects=near, stop=sign)["objects"][0]), 3000.0)

    def test_route_miss(self):
        # The planner wants the right lane (a same-direction lane at y -3.5) and its lane change has started
        # (execute to the right): a lane-branch sample misses the route, 5000 once; a right-branch sample pays
        # the lane change, 2 x 80 = 160.
        """필요한 차로 변경을 놓친 경로에 비용 부과"""
        lanes = straight_scene()["lanes"][:2] + [{"pts": [[x, -3.5] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": 1}]
        x, v = [np.zeros(80)], [np.zeros(80)]
        moving = {"state": "execute", "side": 1}
        got = self.terms(x, v, lanes=lanes, teacher={"want_side": 1}, lane_change=moving)["route"]
        self.assertAlmostEqual(float(got[0]), 5000.0, places=3)
        got = self.terms(x, v, branch="right/go", lanes=lanes, teacher={"want_side": 1}, lane_change=moving)["route"]
        self.assertAlmostEqual(float(got[0]), 160.0, places=3)
        # The same want while the lane change signals or waits for its gap (00:00:23.6 of drive 20261209-235433:
        # MPPI's left branch 0.1 s after "signalling", over the lane line 2 s after the turn signal): the lane
        # branch is the route, 0; there is no right branch (02:56:56 of drive 20261210-023651: an objects cost of
        # 47k on the lane outweighed the miss and MPPI moved over in WaitGap). Without the request rule the right
        # branch misses it, 160 + 5000.
        for state in ({"state": "signal", "side": 1}, {"state": "wait_gap", "side": 1}, None):
            got = self.terms(x, v, lanes=lanes, teacher={"want_side": 1}, lane_change=state)["route"]
            self.assertAlmostEqual(float(got[0]), 0.0, places=3)
            self.assertEqual(self.laterals(lanes=lanes, teacher={"want_side": 1}, lane_change=state), {"lane"})
            got = self.terms(x, v, branch="right/go", request=False, lanes=lanes, teacher={"want_side": 1}, lane_change=state)["route"]
            self.assertAlmostEqual(float(got[0]), 5160.0, places=3)
        self.assertEqual(self.laterals(lanes=lanes, teacher={"want_side": 1}, lane_change=moving), {"lane", "right"})
        # No side wanted (40 of 62 side episodes of that drive: MPPI raised the lever by itself and withdrew it):
        # no side branch, the left lane beside the truck included.
        self.assertEqual(self.laterals(), {"lane"})
        # The tree signals for a lane end's merge before the lane is there (no lane file on the left, rel -1;
        # 00:02:05-08 of drive 20261209-235433): the lane branch stays on the route, 0.
        lanes = [{**l, "rel": None} if l.get("rel") == -1 else l for l in straight_scene()["lanes"]]
        got = self.terms(x, v, lanes=lanes, teacher={"want_side": -1})["route"]
        self.assertAlmostEqual(float(got[0]), 0.0, places=3)

    def laterals(self, lane_change=None, **extra):
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        sc = straight_scene(**extra)
        if lane_change:
            sc["ego"]["lane_change"] = lane_change
        mp.trailer_length = 13.6
        return {b.lateral for b in mp.branches(sc, mp.world(sc))}

    def test_leaving_the_route(self):
        # No side wanted. The truck's lane is on the route; the left lane (y +3.5) is not: a left-branch
        # sample leaves the route, 160 + 5000. With the left lane on the route too: 160.
        """진입한 차로가 경로에 속하지 않을 때 이탈 비용 부과"""
        for left_on, want in ((False, 5160.0), (True, 160.0)):
            lanes = straight_scene()["lanes"]
            lanes = [{**lanes[0], "on_route": True}, {**lanes[1], "on_route": left_on}, lanes[2]]
            got = self.terms([np.zeros(80)], [np.zeros(80)], branch="left/go", request=False, lanes=lanes)["route"]
            self.assertAlmostEqual(float(got[0]), want, places=3)

    @staticmethod
    def split_lane(y, x_end, rel, first_on=True, then_on=False, x_from=-60, x_last=150):
        """A lane at y from x_from on the route (first_on) up to x_end, its continuation to x_last (then_on)."""
        return [{"pts": [[x, y] for x in range(x_from, x_end + 1, 2)], "width_m": 3.5, "kind": "road", "rel": rel, "on_route": first_on},
                {"pts": [[x, y] for x in range(x_end, x_last + 1, 2)], "width_m": 3.5, "kind": "road", "rel": None, "on_route": then_on}]

    def test_side_lane_leaving_the_route_ahead(self):
        # No side wanted; the own lane on the route throughout. The left lane (y +3.5) is on the route up to x 40
        # and then goes on off it: its run ends at station 41. At 10 m/s a lane change takes L = max(50, 3 x 10 + 20)
        # = 50 m, over and back 100 m; the lane data on the route reach the stations' end 120 (8 s x 10 + 40), so
        # ends up to min(100, 120 - 10) = 100 count: 41 does, the own lane is on the route there: 160 + 5000.
        """옆 차로가 앞에서 경로와 갈라질 때 이탈 비용 부과"""
        own = {**straight_scene()["lanes"][0], "on_route": True}
        lanes = [own] + self.split_lane(3.5, 40, -1)
        got = self.terms([np.zeros(80)], [np.zeros(80)], v0=10.0, branch="left/go", request=False, lanes=lanes)["route"]
        self.assertAlmostEqual(float(got[0]), 5160.0, places=3)

    def test_side_route_end_against_the_change_length(self):
        # The left lane leaves the route at x 110 (run end at station 111). At 10 m/s ends count up to 100: 160.
        # At 20 m/s L = 80, over and back 160; the stations reach 200 but the lane data 150, so ends count up to
        # min(160, 150 - 10) = 140: 111 does, 160 + 5000.
        """차로 변경에 필요한 길이와 옆 차로의 남은 길이 비교"""
        own = {**straight_scene()["lanes"][0], "on_route": True}
        lanes = [own] + self.split_lane(3.5, 110, -1)
        for v0, want in ((10.0, 160.0), (20.0, 5160.0)):
            got = self.terms([np.zeros(80)], [np.zeros(80)], v0=v0, branch="left/go", request=False, lanes=lanes)["route"]
            self.assertAlmostEqual(float(got[0]), want, places=3)

    def test_own_lane_leaving_the_route_ahead(self):
        # The own lane is on the route up to x 40 and goes on off it; the right lane (y -3.5, same way) is on the
        # route throughout. The own run ends at station 41, within 100 (as above), where the right lane is on
        # the route: a lane-branch sample misses, 5000 (no lane change); the right branch is the route's, 160.
        """현재 차로가 앞에서 경로와 갈라지는 경우의 이탈 비용"""
        right = {"pts": [[x, -3.5] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": 1, "on_route": True}
        lanes = self.split_lane(0.0, 40, 0) + [right]
        got = self.terms([np.zeros(80)], [np.zeros(80)], v0=10.0, lanes=lanes)["route"]
        self.assertAlmostEqual(float(got[0]), 5000.0, places=3)
        got = self.terms([np.zeros(80)], [np.zeros(80)], v0=10.0, branch="right/go", request=False, lanes=lanes)["route"]
        self.assertAlmostEqual(float(got[0]), 160.0, places=3)
        # The route line ending at x 30: the stations past it lie on its straight extension, and the end at 41
        # lies past 30: no miss, 0.
        short = [[x, 0.0] for x in range(-20, 32, 2)]
        got = self.terms([np.zeros(80)], [np.zeros(80)], v0=10.0, lanes=lanes, route=short)["route"]
        self.assertAlmostEqual(float(got[0]), 0.0, places=3)

    def test_route_runs_over_short_gaps_and_not_past_the_data(self):
        # The left lane on the route in two pieces, x -60..40 and 43..150: stations 41 and 42 have no left lane, a
        # gap of 2 stations (at most 3 join): 160. At 20 m/s, own lane data to x 150 and the left lane's to 147:
        # its run ends at 148, past min(160, 150 - 10) = 140, at the data's edge: 160.
        """짧은 경로 단절은 잇되 관측 범위 너머로 연장하지 않음"""
        own = {**straight_scene()["lanes"][0], "on_route": True}
        gap = [self.split_lane(3.5, 40, -1, then_on=True)[0], self.split_lane(3.5, 43, None, x_from=43, then_on=True)[1]]
        got = self.terms([np.zeros(80)], [np.zeros(80)], v0=10.0, branch="left/go", request=False, lanes=[own] + gap)["route"]
        self.assertAlmostEqual(float(got[0]), 160.0, places=3)
        short = self.split_lane(3.5, 147, -1)[:1]
        got = self.terms([np.zeros(80)], [np.zeros(80)], v0=20.0, branch="left/go", request=False, lanes=[own] + short)["route"]
        self.assertAlmostEqual(float(got[0]), 160.0, places=3)

    def test_red_at_exact_bumper_contact(self):
        """앞범퍼가 적색 신호 정지선에 닿는 경계에서 비용 발생"""
        x = np.minimum(.5 * np.arange(1, 81), np.array([29.99, 30.0])[:, None])
        got = self.terms(x, np.zeros_like(x), lights=[[30., 2, 10.]])["lines"]
        self.assertEqual(float(got[0]), 0.)
        self.assertGreater(float(got[1]), 0.)

    def test_red_counts_past_its_end(self):
        # Red for 2 s at 40 m from the front (front s 5.2 + 40 = 45.2), then 1 s of red-amber: at 16.2 m/s the
        # front passes it at 2.47 s (first step 2.5 s), at 9 m/s at 4.47 s (4.5 s). 2.5 s is within 2 + 1 + 1 s:
        # w_line 5000 + 200 x (front's last s 5.2 + 129.6 - 45.2 = 89.6) = 22920; 4.5 s is not: 0.
        """적색 종료 후 통과 시점에 따른 신호 위반 비용 구분"""
        t = 0.1 * np.arange(1, 81)
        v_late, v_after = 40.5 / 2.5, 40.5 / 4.5
        got = self.terms([v_late * t, v_after * t], [np.full(80, v_late), np.full(80, v_after)], v0=10.0,
                         lights=[[40.0, 2, 2.0]], stop={"reason": 0, "distance_m": -1.0})["lines"]
        self.assertAlmostEqual(float(got[0]), 5000 + 200 * (5.2 + v_late * 8.0 - 45.2), delta=1.0)
        self.assertAlmostEqual(float(got[1]), 0.0, delta=1e-3)


class Costs(_CostCases, unittest.TestCase):
    device = "cpu"

    def test_side_lane_missing_briefly(self):
        # The side lane file switching on and off every 0.5 s (02:43:27 of drive 20261210-023651): a lane seen for
        # this want and missing for less than lane_change_fsm.hpp's lane_gone_hold_s (2.5 s) still counts. Seen at
        # t 10, missing at 11 and 12.4: wanted; missing at 12.5 (2.5 s): no longer; a new want (-1 to 1) never seen: 0.
        """옆 차로가 잠시 사라져도 전환 의도를 유지하고 만료 시 해제"""
        sc = straight_scene(teacher={"want_side": -1})
        gone = straight_scene(teacher={"want_side": -1}, lanes=[{**l, "rel": None} if l.get("rel") == -1 else l for l in sc["lanes"]])
        want, seen = P.wanted_side(sc)
        self.assertEqual((want, seen), (-1, (-1, 10.0)))
        for t, expect in ((11.0, -1), (12.4, -1), (12.5, 0)):
            self.assertEqual(P.wanted_side({**gone, "t": t}, seen)[0], expect)
        self.assertEqual(P.wanted_side({**gone, "t": 11.0, "teacher": {"want_side": 1}}, seen)[0], 0)
        self.assertEqual(P.wanted_side({**gone, "t": 11.0})[0], 0)

    def test_lane_gone_hold_is_the_fsm_value(self):
        """옆 차로 소실 허용 시간이 C++ 상태기계와 일치"""
        src = (pathlib.Path(__file__).resolve().parents[3] / "ros2" / "src" / "ets2_autonomy" / "src" / "planning"
               / "lane_change_fsm.hpp").read_text(encoding="utf-8")
        self.assertEqual(float(re.search(r"double\s+lane_gone_hold_s\s*=\s*([0-9.]+)\s*;", src).group(1)), P.LANE_GONE_HOLD_S)

    def test_next_lane_behind_is_not_a_follower(self):
        # Two cars 10 m behind the axle at 10 m/s, one in the truck's lane (y 0), one in the next lane
        # (y +3.5): the first brakes for the truck (a follower), the second can be beside the tractor in a
        # lane change (not one).
        """옆 차로의 뒤차를 자차 추종 차량으로 오인하지 않음"""
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.trailer_length = 13.6
        cars = [[-10.0, 0.0, 0.0, 10.0, 4.6, 1.9, 0.0, 0, 7], [-10.0, 3.5, 0.0, 10.0, 4.6, 1.9, 0.0, 1, 7]]
        w = mp.world(straight_scene(objects=cars))
        self.assertEqual(w["follower"].tolist(), [True, False])


class Band(unittest.TestCase):
    @staticmethod
    def shifted(dy, **extra):
        """straight_scene with the route and its lanes moved by dy: the truck (axle at the origin) is -dy off the route line."""
        sc = straight_scene(**extra)
        sc["route"] = [[x, y + dy] for x, y in sc["route"]]
        sc["lanes"] = [{**l, "pts": [[x, y + dy] for x, y in l["pts"]]} for l in sc["lanes"]]
        return sc

    def test_start_off_centre_widens_its_side(self):
        # The axle 0.6 m left of the route line on a 3.5 m lane: the trailer's left side (half width 1.275) lies
        # 0.6 + 1.275 - 1.75 = 0.125 m past the lane's left edge (the tractor's, 1.25, 0.1). The band's left side
        # widens by 0.125, the right not; the start is in it, so samples are left in the band.
        """차로 중심에서 벗어난 출발 위치까지 탐색 폭 확대"""
        mp = P.RoadMppi(P.Config(samples=256), device="cpu", graph=False)
        mp.solve(self.shifted(-0.6))
        self.assertEqual(mp.last["band"]["widened"], [0.0, 0.125])
        self.assertEqual(mp.last["band"]["none_in"], [])

    def test_route_line_moved_onto_the_target(self):
        # The tree's change to the left executes and drive_speed has moved the route line onto the target lane: the
        # truck is in the lane 3.5 m right of it (rel 1), and the next lane left (rel -1) is 3.5 m left of it. That
        # lane is no target: the band is the route lane widened on the right by the body's reach past it now,
        # 3.5 + 1.275 - 1.75 = 3.025. The left branch to rel -1 loses; the plan keeps the tractor (half width 1.25)
        # left of the route lane's left edge, axle y <= 3.5 + 1.75 - 1.25 = 4.0 in the truck's frame.
        """목표 차로로 경로를 옮긴 뒤 탐색 영역 재배치"""
        sc = self.shifted(3.5, teacher={"want_side": -1})
        sc["lanes"][2] = {"pts": [[x, 0.0] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": 1}
        sc["ego"]["lane_change"] = {"state": "execute", "side": -1}
        mp = P.RoadMppi(P.Config(samples=256), device="cpu", graph=False)
        rows = np.array(mp.solve(sc)["traj"])
        self.assertEqual(mp.last["band"]["widened"], [3.025, 0.0])
        self.assertEqual(mp.last["branch"].split("/")[0], "lane")
        self.assertLessEqual(rows[:, 2].max(), 4.0)

    def test_steer_noise_spread_fits_the_band(self):
        # 3.5 m lane, trailer half width 1.275: room 1.75 - 1.275 = 0.475 m beside the body. At 20 m/s the steering
        # noise is lowered so that the axle's lateral offset after 8 s, rolled out with that noise alone (no
        # acceleration, speed held), spreads by that room: its standard deviation over 4096 rollouts is 0.475 within
        # their sampling error (1 / sqrt(2 x 4096) = 1.1 %). At 2 m/s cfg.sigma_rate is kept.
        """탐색 폭과 속도에 따라 조향 잡음 크기 조절"""
        mp = P.RoadMppi(P.Config(samples=256), device="cpu", graph=False)
        sc = straight_scene()
        sc["ego"].update(v=20.0, set_speed=20.0)
        mp.solve(sc)
        sigma = mp.last["band"]["sigma_rate"]
        self.assertLess(sigma, mp.cfg.sigma_rate)
        gen = torch.Generator().manual_seed(1)
        u = torch.zeros((4096, mp.cfg.horizon, 2))
        u[..., 0] = torch.randn((4096, mp.cfg.horizon), generator=gen) * sigma
        states, _, _, _ = P.rollout(mp.cfg, P.R.RigModel(), torch.zeros(4), torch.tensor([0.0, 20.0, 0.0]), u, False)
        self.assertAlmostEqual(float(states[:, -1, 1].std()), 0.475, delta=0.475 * 0.05)
        slow = P.RoadMppi(P.Config(samples=256), device="cpu", graph=False)
        sc["ego"].update(v=2.0, set_speed=2.0)
        slow.solve(sc)
        self.assertEqual(slow.last["band"]["sigma_rate"], slow.cfg.sigma_rate)

    def test_departs_where_the_trailer_cuts_the_curve(self):
        # A 3.5 m lane, straight to x -3, then a left arc of radius 30 m; the truck stands at the origin heading along x,
        # 0.3 m left of the lane centre (its front is past the lane's right edge, which the band widens by). On the arc the trailer axle runs on radius
        # sqrt(30^2 + 0.513^2 - 7.937^2) = 28.94 when the drive axle keeps to the lane centre: the trailer's inner side
        # (half width 1.275) at 27.66 is 0.59 m past the lane's inner edge (28.25). With the drive axle as far out as
        # the tractor (half width 1.25) fits, 0.5 m, it is at sqrt(30.5^2 + 0.263 - 63.0) - 1.275 = 28.18, still 0.07 m
        # past: every sample that drives through the arc leaves the band. Nothing stops the truck: the plan does not
        # stand at the horizon's end.
        """트레일러가 곡선 안쪽을 지나는 상황에서 출발 가능 여부"""
        th = np.arange(0.0, math.pi / 2, 2 / 30)
        pts = ([[float(x), -0.3] for x in range(-60, -3, 2)] + [[-3 + 30 * math.sin(a), 29.7 - 30 * math.cos(a)] for a in th]
               + [[27.0, 29.7 + y] for y in range(0, 100, 2)])
        sc = straight_scene(route=pts, lanes=[{"pts": pts, "width_m": 3.5, "kind": "road", "rel": 0}])
        sc["ego"].update(v=0.0)
        mp = P.RoadMppi(P.Config(), device="cpu", graph=False)
        rows = np.array(mp.solve(sc)["traj"])
        self.assertFalse(mp.last["held"])
        self.assertGreater(rows[-1, 4], mp.cfg.stand_mps)


@unittest.skipUnless(os.environ.get("ETS2_SLOW_TESTS") and torch.cuda.is_available(), "CUDA and ETS2_SLOW_TESTS (torch.compile takes a minute)")
class CostsCompiled(_CostCases, unittest.TestCase):
    """The same hand-worked costs through the compiled path (fused.py)."""
    device = "cuda"


class Targets(unittest.TestCase):
    def test_target_not_behind_the_front(self):
        # A stop in force 1 m ahead of the front (front s 5.2, line 6.2): the margin would put the target at
        # 4.2, behind the front; it stays at the front, 5.2.
        """정지 목표를 앞범퍼 뒤에 놓지 않음"""
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        sc = straight_scene(stop={"reason": 5, "distance_m": 1.0})
        sc["ego"]["v"] = 0.0
        mp.trailer_length = 13.6
        got = {f"{b.lateral}/{b.longitudinal}": b.line for b in mp.branches(sc, mp.world(sc))}
        self.assertAlmostEqual(got["lane/stop"], 5.2, delta=0.05)


class Seeds(unittest.TestCase):
    nat = None

    def test_stop_and_start(self):
        # First request of the tracker seed, v_ref 15 m/s everywhere, front s 5.2 at the start.
        # Free road from standstill: IDM 1 x (1 - 0) = 1. At 10 m/s, 20 m to the target: min(1 - (10/15)^4,
        # 1.5 x (sqrt(2 x 1.5 x 20) - 10)) = 1.5 x (7.74597 - 10) = -3.38105. Within 0.3 m of it: -1.5.
        """정지와 재출발 상태의 초기 가속 명령 구분"""
        cfg = P.Config()
        pf = W.PathFrame.build([[x, 0.0] for x in range(-20, 252, 2)], 200)
        tg = np.zeros((1, len(pf.s)))
        vref = np.full(len(pf.s), 15.0)
        m = P.R.RigModel()
        free = P.tracker_seed(cfg, m, pf, 0.0, 0.0, 0.0, tg, np.array([math.nan]), vref)
        self.assertAlmostEqual(free[0, 0, 1], 1.0, places=6)
        stop = P.tracker_seed(cfg, m, pf, 10.0, 0.0, 0.0, tg, np.array([25.2]), vref)
        self.assertAlmostEqual(stop[0, 0, 1], -3.38105, places=4)
        stand = P.tracker_seed(cfg, m, pf, 0.0, 0.0, 0.0, tg, np.array([5.4]), vref)
        self.assertAlmostEqual(stand[0, 0, 1], -1.5, places=6)

    def test_brakes_for_the_reference_ahead(self):
        # At 20 m/s with v_ref 20 up to 30 m ahead of the drive axle and 10 beyond: IDM alone asks 1 - (20/20)^4 = 0;
        # the speed 2 s (40 m) ahead is 10, reached by then at (10^2 - 20^2) / (2 x 40) = -3.75.
        """전방 제한속도에 맞춰 초기 감속 명령 생성"""
        cfg = P.Config()
        pf = W.PathFrame.build([[x, 0.0] for x in range(-20, 252, 2)], 200)
        tg = np.zeros((1, len(pf.s)))
        vref = np.where(pf.s < 30.0, 20.0, 10.0)
        seed = P.tracker_seed(cfg, P.R.RigModel(), pf, 20.0, 0.0, 0.0, tg, np.array([math.nan]), vref, self.nat)
        self.assertAlmostEqual(seed[0, 0, 1], -3.75, places=6)
        # Standing 3.3 m before its line: IDM 1.0 against 1.5 x sqrt(2 x 1.5 x 3.3) = 4.72; it moves up to the line.
        creep = P.tracker_seed(cfg, P.R.RigModel(), pf, 0.0, 0.0, 0.0, tg, np.array([8.5]), np.full(len(pf.s), 15.0), self.nat)
        self.assertAlmostEqual(creep[0, 0, 1], 1.0, places=6)


@unittest.skipUnless(NV.load() is not None, "no mppi_world.dll (apps/sim build target mppi_world)")
class Native(unittest.TestCase):
    """The C++ preparation (native.py) against values worked by hand."""

    def setUp(self):
        self.nat = NV.Native(NV.load())
        self.times = np.arange(0, 81) * 0.1

    def test_defaults_are_the_python_constants(self):
        """네이티브 도로 모델과 Python 기본 매개변수 일치"""
        out = np.zeros(NV.load().mppi_world_param_count())
        NV.load().mppi_world_default_params(out.ctypes.data)
        np.testing.assert_array_equal(out, NV.road_params())

    def test_path_stations(self):
        # A route along x from -20 to 120 through the drive axle: the axle projects 20 m along it. Stations
        # from 30 m behind to 150 m ahead, every 1 m: 181, x -30 to 150 (the line extended straight on
        # behind its start), heading 0; the route reaches 120 m past the axle.
        """경로 길이와 거리별 기준점 생성"""
        xy, hd, s, length = self.nat.path([[-20.0, 0.0], [0.0, 0.0], [120.0, 0.0]], 150.0)
        self.assertEqual(len(s), 181)
        np.testing.assert_allclose(s, np.arange(-30.0, 151.0), atol=1e-9)
        np.testing.assert_allclose(xy, np.stack([np.arange(-30.0, 151.0), np.zeros(181)], 1), atol=1e-9)
        np.testing.assert_allclose(hd, 0.0)
        self.assertAlmostEqual(length, 120.0)

    def test_lane_points(self):
        # A 3-4-5 lane: points every 1 m, 0.6 and 0.8 per metre, heading atan2(4, 3) = 0.927295. A lane of
        # 2.5 m along x from 10: x 10, 11, 12 and its end 12.5. A lane with its first point repeated:
        # the points of the 2 m lane, 0, 1, 2. Two equal points alone: no lane, no points.
        """차로 좌표 변환 결과 비교"""
        sc = {"lanes": [{"pts": [[0.0, 0.0], [3.0, 4.0]]}, {"pts": [[10.0, 0.0], [12.5, 0.0]]},
                        {"pts": [[0.0, 9.0], [0.0, 9.0], [2.0, 9.0]]}, {"pts": [[-145.41, -30.4], [-145.41, -30.4]]}]}
        xy, _ = self.nat.prepare(sc, self.times)
        want = [[0.6 * k, 0.8 * k] for k in range(6)] + [[10, 0], [11, 0], [12, 0], [12.5, 0]] + [[0, 9], [1, 9], [2, 9]]
        np.testing.assert_allclose(xy, want, atol=1e-12)

    def test_straight_object_without_lanes(self):
        # No lanes: the object goes straight on its heading. At (5, 2) heading 0, 10 m/s: x 10 at 0.5 s, 15 at
        # 1 s, 85 at 8 s; size 0 is the default 4.6 m (half 2.3), width 2 (half 1).
        """차로 정보가 없을 때 물체의 직진 예측"""
        sc = {"lanes": [], "objects": [[5.0, 2.0, 0.0, 10.0, 0.0, 2.0, 0.0, 0, 1]]}
        _, (cen, yaw, half, owner, speed) = self.nat.prepare(sc, self.times)
        self.assertEqual(cen.shape, (1, 81, 2))
        np.testing.assert_allclose(cen[0, [5, 10, 80]], [[10, 2], [15, 2], [85, 2]], atol=1e-9)
        np.testing.assert_allclose(yaw, 0.0)
        np.testing.assert_allclose(half, [[2.3, 1.0]])
        self.assertEqual((int(owner[0]), float(speed[0])), (0, 10.0))

    def test_object_on_a_lane_brakes(self):
        # On a lane along x (y 0, 0 to 100 m), 0.5 m left of it, 10 m/s braking 2 m/s^2: it stands after
        # 5 s, 25 m on. At 2 s: 10 x 2 - 0.5 x 2 x 4 = 16 m on, x 21; at 8 s: x 30. It keeps its 0.5 m offset.
        """차로 위에서 제동하는 물체의 위치 예측"""
        sc = {"lanes": [{"pts": [[float(x), 0.0] for x in range(0, 102, 2)]}],
              "objects": [[5.0, 0.5, 0.0, 10.0, 4.0, 1.8, -2.0, 0, 1]]}
        _, (cen, _, _, _, _) = self.nat.prepare(sc, self.times)
        np.testing.assert_allclose(cen[0, [20, 80]], [[21, 0.5], [30, 0.5]], atol=1e-9)

    def test_stations_beside_lanes(self):
        # Corridor.test_bounds_and_neighbours on the C++ path: left neighbour 3.5, none on the right, edges
        # 5.25 and -1.75.
        """네이티브 경로 기준점과 옆 차로의 거리 계산"""
        sc = straight_scene()
        pf = W.PathFrame.build(sc["route"], 200)
        xy, _ = self.nat.prepare(sc, self.times)
        q = np.stack([x.numpy() for x in pf.lookup(torch.as_tensor(xy, dtype=torch.float32))])
        st = self.nat.stations(pf, sc, q)
        k = int(round((20 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.left[k], 3.5, places=3)
        self.assertTrue(np.isnan(st.right[k]))
        self.assertAlmostEqual(st.edge_left[k], 5.25, places=3)
        self.assertAlmostEqual(st.edge_right[k], -1.75, places=3)

    def test_successor_past_a_lane_of_equal_points(self):
        # Corridor.test_successor_past_a_lane_of_equal_points on the C++ path: the right target at x 80 is the
        # successor's -13.5, and the solve answers.
        """네이티브 모델에서 길이 없는 차로 뒤의 연결 차로 선택"""
        sc = exit_after_point_scene()
        pf = W.PathFrame.build(sc["route"], 200)
        xy, _ = self.nat.prepare(sc, self.times)
        q = np.stack([x.numpy() for x in pf.lookup(torch.as_tensor(xy, dtype=torch.float32))])
        st = self.nat.stations(pf, sc, q)
        k = int(round((80 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.right[k], -13.5, delta=0.125)
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        self.assertIsNotNone(mp.native)
        self.assertEqual(len(mp.solve(sc)["controls"]["accel"]), 80)

    def test_tracker_seed_first_step(self):
        # Seeds.test_stop_and_start on the C++ path: from standstill 1.0 (and no steering in the delay step),
        # at 10 m/s 20 m before the target -3.38105, within 0.3 m of it -1.5.
        """네이티브 추종기의 첫 가속 명령 비교"""
        cfg = P.Config()
        pf = W.PathFrame.build([[x, 0.0] for x in range(-20, 252, 2)], 200)
        tg = np.zeros((1, len(pf.s)))
        vref = np.full(len(pf.s), 15.0)
        m = P.R.RigModel()
        free = P.tracker_seed(cfg, m, pf, 0.0, 0.0, 0.0, tg, np.array([math.nan]), vref, self.nat)
        self.assertEqual(free.shape, (1, 80, 2))
        self.assertAlmostEqual(free[0, 0, 1], 1.0, places=6)
        self.assertEqual(free[0, 0, 0], 0.0)
        stop = P.tracker_seed(cfg, m, pf, 10.0, 0.0, 0.0, tg, np.array([25.2]), vref, self.nat)
        self.assertAlmostEqual(stop[0, 0, 1], -3.38105, places=4)
        stand = P.tracker_seed(cfg, m, pf, 0.0, 0.0, 0.0, tg, np.array([5.4]), vref, self.nat)
        self.assertAlmostEqual(stand[0, 0, 1], -1.5, places=6)

    def test_tracker_seed_brakes_for_the_reference_ahead(self):
        """네이티브 추종기의 전방 제한속도 감속 비교"""
        Seeds.test_brakes_for_the_reference_ahead(self)


class Controls(unittest.TestCase):
    def test_answer_controls(self):
        # Steering points at 0, 0.1, ... 8 s (81) in applied units and 80 requests; the first point is the
        # front angle now (held one step): 0.0707 rad / 0.707 rad per unit = 0.1.
        """선택한 궤적에서 조향과 가속 명령 복원"""
        mp = P.RoadMppi(P.Config(samples=128), device="cpu", graph=False)
        sc = straight_scene()
        sc["ego"]["steer"] = 0.0707
        u = mp.solve(sc)["controls"]
        self.assertEqual((len(u["steer"]), len(u["accel"])), (81, 80))
        self.assertAlmostEqual(u["dt"], 0.1)
        self.assertAlmostEqual(u["steer"][0], 0.1, places=4)

    def test_warm_leaves_no_trace(self):
        # Two scenes in a row (the second 1 s later, 10 m on) from a warmed planner and from a fresh one with
        # the same seed: the same answers, as the warm-up restores the random state, rig model and memory.
        """예열이 첫 주행 계획을 변경하지 않는지 비교"""
        sc1 = straight_scene()
        sc2 = straight_scene(t=11.0, pose=[10.0, 0.0, 0.0])
        sc2["ego"]["trailer"] = {}
        warmed = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        self.assertGreater(warmed.warm(), 0.0)
        fresh = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        for sc in (sc1, sc2):
            self.assertEqual(warmed.solve(sc), fresh.solve(sc))


class Drive(unittest.TestCase):
    def test_stop_line_and_free_road(self):
        # A free straight road at 10 m/s toward 15 m/s set speed: the answer speeds up and stays within
        # 0.3 m of the lane centre over the first 3 s (the part followed before the next answers). A stop in
        # force 30 m ahead: the answer's front (axle + 5.2 m) stays behind the line and the truck stands.
        """정지선 유무에 따른 종단 속도와 경로 선택"""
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
