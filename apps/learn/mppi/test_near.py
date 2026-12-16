"""Unit tests of the near grid (near.py) and its use in the road MPPI. Expected values are worked by hand
in the comments.

검증 수준: 단위 시험  [near](near.py) [planner](planner.py)
"""
import json
import math
import os
import unittest

import numpy as np
import torch

from . import near as NR
from . import planner as P


def one_cell(i, j, nx=40, ny=40):
    occ = np.zeros((ny, nx), dtype=bool)
    occ[j, i] = True
    return occ


class Contract(unittest.TestCase):
    def test_swept_box_against_whole_rotated_cell(self):
        """회전한 격자 전체와 차체 이동 영역의 교차 판정"""
        from . import road_static, scene

        # Rotate the unit cell [1,2] x [1,2] by 90 degrees about (3,0).
        # In world coordinates it still spans [1,2] x [1,2]. A half-metre
        # box extends to 0.9 or 1.1. Neither position contains the cell centre.
        grid = NR.Near(np.packbits(one_cell(1, 1, 3, 3)), 3, 3, 3., 0., math.pi / 2, 1.)
        for x, expected in [(.65, .1), (.85, -.1)]:
            b = scene.rect(np.array([x]), np.array([1.5]), np.zeros(1), .25, .25, .25)
            gaps, covered = road_static.cell_gap([b], grid)
            self.assertTrue(covered[0])
            self.assertAlmostEqual(gaps[0], expected)

    def test_bit_order(self):
        # nx 3, ny 2, the obstacle at i 2, j 1: bit 1 x 3 + 2 = 5, most significant first: 0b00000100 = 4,
        # base64 of the one byte 0x04 is "BA==".
        """근접 점유 정보의 비트 순서와 좌표 원점 복원"""
        occ = np.zeros((2, 3), dtype=bool)
        occ[1, 2] = True
        f = NR.encode(occ, 1.0, -2.0, 0.5)
        self.assertEqual(f["bits"], "BA==")
        n = NR.decode(json.loads(json.dumps(f)))
        np.testing.assert_array_equal(n.occupancy(), occ)
        self.assertEqual((n.x0, n.y0, n.yaw, n.nx, n.ny), (1.0, -2.0, 0.5, 3, 2))

    def test_short_bits_are_no_grid(self):
        # 3 x 3 cells need 9 bits: one byte is too short.
        """잘린 비트열을 유효한 점유 지도로 사용하지 않음"""
        self.assertIsNone(NR.decode({"cell": 0.25, "x": 0, "y": 0, "yaw": 0, "nx": 3, "ny": 3, "bits": "BA=="}))
        self.assertIsNone(NR.decode(None))

    def test_from_world_places_the_cell(self):
        # World grid at the origin, cell 0.25, the obstacle at i 60, j 30: centre (15.125, 7.625). The drive
        # axle at (10, 5) heading 30 degrees: offset (5.125, 2.625), in the ego frame
        # x = 5.125 cos 30 + 2.625 sin 30 = 5.75088, y = -5.125 sin 30 + 2.625 cos 30 = -0.28917.
        """세계 좌표 장애물을 차량 기준 격자에 배치"""
        world = np.zeros((100, 100), dtype=bool)
        world[30, 60] = True
        n = NR.decode(NR.from_world(world, 0.0, 0.0, 0.25, (10.0, 5.0, math.radians(30))))
        j, i = np.argwhere(n.occupancy())[0]
        c, s = math.cos(n.yaw), math.sin(n.yaw)
        u, v = (i + 0.5) * n.cell, (j + 0.5) * n.cell
        self.assertEqual(n.occupancy().sum(), 1)
        self.assertAlmostEqual(n.x0 + u * c - v * s, 5.75088, places=3)
        self.assertAlmostEqual(n.y0 + u * s + v * c, -0.28917, places=3)


class Field(unittest.TestCase):
    def test_values_about_one_cell(self):
        # One obstacle at cell (10, 10) of a grid at the origin: centre (2.625, 2.625). 1.0 m ahead of it the
        # field is 1.0 - 0.125 = 0.875; at (+0.75, +1.0) it is 1.25 - 0.125 = 1.125; at its centre -0.125.
        """점유 셀 경계 양쪽의 부호 있는 거리"""
        n = NR.decode(NR.encode(one_cell(10, 10), 0.0, 0.0, 0.0))
        fld = NR.field(NR.occupancy_tensor(n, "cpu"))
        v = NR.lookup(fld, NR.meta(n, "cpu"), torch.tensor([[3.625, 2.625], [3.375, 3.625], [2.625, 2.625], [-1.0, 2.0]]))
        np.testing.assert_allclose(v.numpy(), [0.875, 1.125, -0.125, NR.SDF_MAX_M], atol=1e-5)

    def test_rotated_grid_and_buffer(self):
        # yaw 90 degrees, origin (5, -1): cell (i, j) is centred at (5 - (j + 0.5) 0.25, -1 + (i + 0.5) 0.25),
        # the obstacle (10, 10) at (2.375, 1.625). The point 1.0 m from it along x, (3.375, 1.625), is the
        # centre of cell (10, 6): 0.875. The same grid in the corner of a 64-cell buffer gives the same.
        """회전 격자에서 완충 거리 적용"""
        n = NR.decode(NR.encode(one_cell(10, 10), 5.0, -1.0, math.pi / 2))
        q = torch.tensor([[3.375, 1.625]])
        m = NR.meta(n, "cpu")
        self.assertAlmostEqual(float(NR.lookup(NR.field(NR.occupancy_tensor(n, "cpu")), m, q)[0]), 0.875, places=5)
        self.assertAlmostEqual(float(NR.lookup(NR.field(NR.occupancy_tensor(n, "cpu", 64)), m, q)[0]), 0.875, places=5)

    def test_cost(self):
        # Radius 1.0 about the obstacle at (2.625, 2.625), three steps moving off it. Step 1: centre 1.0 m off, field 0.875,
        # depth 0.125: 3000 + 30000 x 0.125 + 100 x (0.3 + 0.125)^2 = 3000 + 3750 + 18.0625 = 6768.0625. Step 2: 1.25 m off,
        # field 1.125, clearance 0.125, the contact and its depth kept: 3000 + 3750 + 100 x 0.175^2 = 6753.0625. Step 3: 1.5 m
        # off, clearance 0.375 > 0.3: 6750. A sample that never touches pays only the clearance: 3.0625, 0.
        """장애물과 여유 거리에 따른 비용 비교"""
        n = NR.decode(NR.encode(one_cell(10, 10), 0.0, 0.0, 0.0))
        fld, m = NR.field(NR.occupancy_tensor(n, "cpu")), NR.meta(n, "cpu")
        centres = torch.tensor([[[[3.625, 2.625]], [[3.875, 2.625]], [[4.125, 2.625]]],
                                [[[3.875, 2.625]], [[4.125, 2.625]], [[4.125, 2.625]]]])
        c = NR.cost(P.Config(), fld, m, centres, torch.tensor([1.0]))
        np.testing.assert_allclose(c.numpy(), [[6768.0625, 6753.0625, 6750.0], [3.0625, 0.0, 0.0]], rtol=1e-5)


def single_lane_scene(near=None, zone=True):
    """One 3.5 m lane on the route line y 0; zone: a low-speed zone row (kind 1) from 50 m behind the front on."""
    route = [[float(x), 0.0] for x in range(-20, 252, 2)]
    scene = {"t": 0.0, "pose": [0.0, 0.0, 0.0], "route": route,
             "lanes": [{"pts": [[float(x), 0.0] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": 0, "on_route": True}],
             "objects": [], "lights": [], "junctions": [], "stop": {"reason": 0, "distance_m": -1.0}, "teacher": {"want_side": 0},
             "ego": {"v": 5.0, "a": 0.0, "steer": 0.0, "hitch": 0.0, "set_speed": 5.0, "speed_limit": -1.0,
                     "trailer": {"c_m": 0.513, "l2_m": 7.937, "length_m": 13.6}}}
    if zone:
        scene["speed_limits"] = [[-50.0, 5.0, 1]]
    if near is not None:
        scene["near"] = near
    return scene


def gap_grid():
    """x 0..50, y -10..10 (yaw 0, origin (0, -10)); blocked for x 30-32 below y 1 and above y 6."""
    occ = np.zeros((80, 200), dtype=bool)
    occ[0:44, 120:128] = True
    occ[64:80, 120:128] = True
    return NR.encode(occ, 0.0, -10.0, 0.0)


class Detour(unittest.TestCase):
    def test_observed_plaza_uses_obstacles_instead_of_lane_width(self):
        # A nominal 3.5 m lane runs across a 20 m wide plaza, up to station 15.
        # The grid covers x 0..50. The trailer may cut across the plaza but the
        # centre line and its ordinary edges beyond the plaza are unchanged.
        """광장에서는 관측된 장애물로 통행 가능 폭 결정"""
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        scene = single_lane_scene(gap_grid())
        scene["speed_limits"].append([15., 5., 0])
        w = mp.world(scene)
        mp.near_grid(w, mp.branches(scene, w))
        mp.band(w)
        for x, bound in ((-5, 1.75), (5, math.inf), (20, 1.75)):
            k = np.argmin(abs(w["pf"].s - x))
            self.assertEqual(w["st"].edge_left[k], bound)
            self.assertEqual(w["st"].edge_right[k], -bound)

    def test_tail_only_obstacle_and_detach(self):
        # At rest, the second kingpin is at -9 m. A post at -19 m hits only
        # the last box. The planner must drop the second joint when detached.
        """트레일러 분리 전후 후미 장애물 영향 구분"""
        grid = NR.encode(one_cell(24, 40, 300, 80), -25., -10., 0.)
        scene = single_lane_scene(grid)
        scene["ego"]["v"] = 0.
        scene["ego"]["trailer"] = dict(c_m=.5, l2_m=7., length_m=8., front_m=-1., rear_m=9., half_width_m=1.25,
                                      second=dict(c_m=1.5, l2_m=8., hitch=0., front_m=1.5, rear_m=12., half_width_m=1.25))
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.solve(scene)
        self.assertEqual(mp.rear_reach, 21.)
        self.assertGreater(mp.last["terms"]["near"], 0.)
        scene["ego"]["trailer"] = {}
        mp.solve(scene)
        self.assertEqual(mp.last["terms"]["near"], 0.)

    def test_target_moves_into_the_gap(self):
        # The route line y 0 runs into the block at x 30-32; the gap y 1..6 has the field d - 1 and 6 - d on
        # the line at d. With the trailer the line must keep 1.275 + 0.25 = 1.525: lines 2.75..4.25 are free,
        # the largest smallest field 2.5 at d 3.5. At station 31 the lane target is 3.5 and the corridor's
        # left edge 3.5 + 1.75 = 5.25 (the lane alone gave 1.75).
        """빈 통로를 향해 우회 목표 이동"""
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        scene = single_lane_scene(gap_grid())
        mp.solve(scene)
        self.assertEqual(mp.last["detour"], {"lane": 3.5})
        self.assertIn("near", mp.last["terms"])
        mp.trailer_length, mp.rear_reach = 13.6, 0.513 + 13.6 - 1.2
        w = mp.world(scene)
        br = mp.branches(scene, w)
        mp.near_grid(w, br)
        k = int(round((31 - w["pf"].s[0])))
        self.assertAlmostEqual(float(br[0].target[k]), 3.5, places=5)
        self.assertAlmostEqual(float(w["st"].edge_left[k]), 5.25, places=5)
        self.assertAlmostEqual(float(w["st"].edge_right[k]), -1.75, places=5)

    def test_tight_booth_lane_keeps_its_line(self):
        # Walls along a booth lane, x 10-40, cell centres at y +-1.625 (rows j 33 and 46): the field on the route
        # line is 1.625 - 0.125 = 1.5. The body (half 1.275 with the trailer) on it clears them, though by less than
        # 1.275 + 0.25 = 1.525. The target stays and nothing blocks it: the 2026-12-11 01:16 toll (the route line
        # 1.46 from a cell, the target moved 5.25 m into the next booth lane, the truck stood 25 s at an open gate).
        """좁은 요금소에서 기존 진행선 유지"""
        occ = np.zeros((80, 200), dtype=bool)
        occ[[33, 46], 40:160] = True
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.solve(single_lane_scene(NR.encode(occ, 0.0, -10.0, 0.0)))
        self.assertEqual(mp.last["detour"], {})
        self.assertNotIn("near_blocked", mp.last)

    def test_no_detour_across_a_wall(self):
        # The same walls and a block across the booth lane at x 30-32 (rows 34-45, |y| < 1.5): the route line is
        # blocked from x 29 (field 1.0). Past the walls the lines |y| >= 1.625 + 0.125 + 1.525 = 3.275 are free over the
        # window, but reaching one from the axle (y 0) means sliding through a wall (field -0.125 on y +-1.625 at x 10-28,
        # between the axle at x 0 and the block, where the body moves over). No detour; the first blocked station x 29
        # is 29 - 5.2 = 23.8 ahead of the front, as without walls.
        """벽 너머를 우회 경로로 선택하지 않음"""
        occ = np.zeros((80, 200), dtype=bool)
        occ[[33, 46], 40:160] = True
        occ[34:46, 120:128] = True
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.solve(single_lane_scene(NR.encode(occ, 0.0, -10.0, 0.0)))
        self.assertEqual(mp.last["detour"], {})
        self.assertEqual(mp.last["near_blocked"], {"lane": 23.8})

    def test_outside_a_zone_the_lane_bounds_the_detour(self):
        # The same block outside a low-speed zone. The body (half 1.275 with the trailer) stays on the 3.5 m lane:
        # lines within +-(1.75 - 1.275) = +-0.475, all blocked (the field on line d at x 30 is 1 - d < 1.525). No
        # detour; the first blocked station on the route line is x 29 (field 30 - 29 = 1.0 < 1.275, at x 28 2.0):
        # 29 - 5.2 (front bumper) = 23.8 ahead of the front. The answer keeps the body on the lane (axle |y| <= 0.475)
        # and its front (axle + 5.2) short of the block's face at x 30 (the 2026-12-10 02:41 drive: a detour line
        # 9 m off the lane, across a hatched island into the oncoming lanes).
        """지정 구역 밖에서 차로 경계 안으로 우회 제한"""
        mp = P.RoadMppi(P.Config(samples=512), device="cpu", graph=False)
        rows = np.array(mp.solve(single_lane_scene(gap_grid(), zone=False))["traj"])
        self.assertEqual(mp.last["detour"], {})
        self.assertEqual(mp.last["near_blocked"], {"lane": 23.8})
        self.assertLessEqual(np.abs(rows[:, 2]).max(), 0.475)
        self.assertLess(rows[:, 1].max() + 5.2, 30.0)

    def test_lane_change_under_way_widens_the_bound(self):
        # A same-direction lane on the left (y 3.5). Without a lane change the lane alone bounds the line: blocked.
        # The planner's change to the left executing: lines up to 3.5 + 1.75 - 1.275 = 3.975, the free ones
        # 2.75..3.75, the largest smallest field min(d - 1, 6 - d) 2.5 at d 3.5.
        """차로 변경을 시작한 경우에만 옆 차로까지 우회 허용"""
        scene = single_lane_scene(gap_grid(), zone=False)
        scene["lanes"].append({"pts": [[float(x), 3.5] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": -1, "on_route": True})
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.solve(scene)
        self.assertEqual(mp.last["detour"], {})
        scene["teacher"] = {"want_side": -1}
        scene["ego"]["lane_change"] = {"state": "execute", "side": -1}
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.solve(scene)
        self.assertEqual(mp.last["detour"], {"lane": 3.5})

    def test_cells_in_the_lane_stop_the_plan_in_it(self):
        # 15 m/s on a 3.5 m lane with a same-direction lane on the left (y 3.5), no lane change, outside a zone. Cells
        # across the route lane (y -1.75..1.75) at x 60-62; the left lane is free. The body stays on the route lane:
        # the tractor's circles (half width 1.25) within |y| <= 1.75 - 1.25 = 0.5, so the axle between them too; the
        # front (axle + 5.2) stops short of the cells' face at x 60 (15 m/s needs 28 m at 4 m/s^2; 54.8 m are there).
        # The 2026-12-10 02:47:00 drive: the plan's +4 s and +8 s points went to +4 m, the left lane, with lever 0.
        """진행 차로가 막혀 있으면 장애물 앞에서 정지 계획"""
        occ = np.zeros((80, 320), dtype=bool)
        occ[33:47, 240:248] = True
        scene = single_lane_scene(NR.encode(occ, 0.0, -10.0, 0.0), zone=False)
        scene["ego"].update(v=15.0, set_speed=15.0)
        scene["lanes"].append({"pts": [[float(x), 3.5] for x in range(-60, 152, 2)], "width_m": 3.5, "kind": "road", "rel": -1, "on_route": True})
        mp = P.RoadMppi(P.Config(samples=1024), device="cpu", graph=False)
        answer = mp.solve(scene)
        rows = np.array(answer["traj"])
        self.assertEqual(answer["lever"], 0)
        self.assertLessEqual(np.abs(rows[:, 2]).max(), 0.5)
        self.assertLess(rows[:, 1].max() + 5.2, 60.0)

    def test_no_grid_no_term(self):
        """근접 지도가 없을 때 장애물 비용과 우회 제외"""
        mp = P.RoadMppi(P.Config(samples=64), device="cpu", graph=False)
        mp.solve(single_lane_scene())
        self.assertNotIn("near", mp.last["terms"])
        self.assertNotIn("detour", mp.last)


@unittest.skipUnless(os.environ.get("ETS2_SLOW_TESTS") and torch.cuda.is_available(), "CUDA and ETS2_SLOW_TESTS (torch.compile and closed loops)")
class Slow(unittest.TestCase):
    def test_compiled_near_term_equals_eager(self):
        # The same samples' near term through the compiled path (field built compiled in the fixed buffer)
        # and the eager one (field built eager at the grid's size): straight runs at 5 m/s with steering
        # rates that end beside, in and past the block.
        """컴파일 전후 근거리 장애물 비용 일치"""
        scene = single_lane_scene(gap_grid())
        g = torch.Generator().manual_seed(0)
        u = torch.stack((torch.randn((256, 80), generator=g) * 0.05, torch.zeros((256, 80))), -1).cuda()
        out = {}
        for compiled in (0, 1):
            mp = P.RoadMppi(P.Config(samples=256, compiled=compiled), device="cuda")
            mp.trailer_length, mp.rear_reach = 13.6, 0.513 + 13.6 - 1.2
            w = mp.world(scene)
            br = mp.branches(scene, w)
            mp.near_grid(w, br)
            bo = np.zeros(256, dtype=int)
            ci = mp.cost_inputs(w, br, bo)
            self.assertEqual(ci["fused"], bool(compiled))
            st, sp, ac, de = P.rollout(mp.cfg, mp.m, torch.zeros(4, device="cuda"), torch.tensor([0.0, 5.0, 0.0], device="cuda"), u, True)
            out[compiled] = mp.costs(w, scene, st, sp, ac, de, u, torch.as_tensor(bo, device="cuda"), br, ci)[1]["near"].cpu().numpy()
        self.assertGreater(float((out[0] > 3000).sum()), 10)
        np.testing.assert_allclose(out[1], out[0], rtol=1e-3, atol=0.5)

    def test_toll_closed_loop(self):
        # Through the open left booth (4.0 m) without contact and with the clearance of the zone MPPI's gate
        # (0.52 m), on the route through it and on the route through the blocked middle booth.
        """폐루프 요금소 통과 여부"""
        from . import road_toll as RT
        for route in ("open", "blocked"):
            for trailer in (True, False):
                r = RT.drive(route, trailer, "cuda")
                self.assertTrue(r["pass"], r)
