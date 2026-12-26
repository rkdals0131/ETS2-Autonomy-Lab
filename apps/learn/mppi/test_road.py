"""Road geometry, vehicle dynamics and the native observation packer.

검증 수준: 구성요소 시험  [road](road.py) [차량 운동](dynamics.py) [native](native.py)
"""
import dataclasses
import math
import unittest

import numpy as np
import torch

from . import native as NV
from . import dynamics as P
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
        pf = W.PathFrame.build(sc["route"], 200)
        st = W.Stations.build(pf, sc)
        k = int(round((20 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.left[k], 3.5, places=3)
        self.assertAlmostEqual(st.edge_left[k], 5.25, places=3)
        self.assertAlmostEqual(st.edge_right[k], -1.75, places=3)

    def test_diverging_neighbour_carries_the_target(self):
        # A same-direction lane at y -3.5 to x 40, then its successor turning off at a quarter slope:
        # y = -3.5 - 0.25 (x - 40). It leaves the adjacent band (1.5 x 3.5 = 5.25 m aside) at x 47; past
        # that its centre is the right target: -13.5 at x 80, within 0.25 x 0.5 m (the lane's points every
        # 1 m along it go to the nearest station).
        """갈라지는 옆 차로의 횡좌표를 다음 구간에서도 유지한다."""
        sc = straight_scene()
        sc["lanes"] = sc["lanes"][:2] + [
            {"pts": [[x, -3.5] for x in range(-60, 42, 2)], "width_m": 3.5, "kind": "road", "rel": 1},
            {"pts": [[x, -3.5 - 0.25 * (x - 40)] for x in range(40, 162, 2)], "width_m": 3.5, "kind": "road", "rel": None}]
        pf = W.PathFrame.build(sc["route"], 200)
        st = W.Stations.build(pf, sc)
        k = int(round((80 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.right[k], -13.5, delta=0.125)

    def test_successor_past_a_lane_of_equal_points(self):
        # exit_after_point_scene: chunks 0-3, lane points of chunks 0, 1 and 3 only. The neighbour's successor
        # is chunk 3, its lane points third: the right target at x 80 is the successor's -13.5 (within 0.125, as
        # above).
        """길이 없는 차로를 건너뛰고 다음 구간으로 연결"""
        sc = exit_after_point_scene()
        self.assertEqual([[int(j) for j in s] for s in W.lane_chunks(sc)[1]][1], [3, 2])
        self.assertEqual(W.lane_numbers(sc), ([0, 1, -1, 2], [0, 1, 3]))
        pf = W.PathFrame.build(sc["route"], 200)
        st = W.Stations.build(pf, sc)
        k = int(round((80 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.right[k], -13.5, delta=0.125)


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
        # successor's -13.5.
        """네이티브 모델에서 길이 없는 차로 뒤의 연결 차로 선택"""
        sc = exit_after_point_scene()
        pf = W.PathFrame.build(sc["route"], 200)
        xy, _ = self.nat.prepare(sc, self.times)
        q = np.stack([x.numpy() for x in pf.lookup(torch.as_tensor(xy, dtype=torch.float32))])
        st = self.nat.stations(pf, sc, q)
        k = int(round((80 - pf.s[0]) / W.STATION_M))
        self.assertAlmostEqual(st.right[k], -13.5, delta=0.125)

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
