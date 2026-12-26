"""Near-field geometry, encoding and distance fields.

검증 수준: 단위 시험  [near](near.py)
"""
import json
import math
import unittest

import numpy as np
import torch

from . import near as NR


def one_cell(i, j, nx=40, ny=40):
    occ = np.zeros((ny, nx), dtype=bool)
    occ[j, i] = True
    return occ


class Contract(unittest.TestCase):
    def test_swept_box_against_whole_rotated_cell(self):
        """회전한 격자 전체와 차체 이동 영역의 교차 판정"""
        from . import scene

        # Rotate the unit cell [1,2] x [1,2] by 90 degrees about (3,0).
        # In world coordinates it still spans [1,2] x [1,2]. A half-metre
        # box extends to 0.9 or 1.1. Neither position contains the cell centre.
        grid = NR.Near(np.packbits(one_cell(1, 1, 3, 3)), 3, 3, 3., 0., math.pi / 2, 1.)
        for x, expected in [(.65, .1), (.85, -.1)]:
            b = scene.rect(np.array([x]), np.array([1.5]), np.zeros(1), .25, .25, .25)
            gaps, covered = NR.cell_gap([b], grid)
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