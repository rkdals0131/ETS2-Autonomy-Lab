"""Hand-computed checks of the future occupancy measures and the two reference predictors; the
forecaster's shapes and its weights' names.

Cell (i, j) has its centre at (-40 + 0.5 (i + 0.5), -40 + 0.5 (j + 0.5)); a box edge at x = a
covers the rows whose centre is >= a, so x in [a, b] is i from ceil(2 a + 79.5) to floor(2 b + 79.5)
and y in [c, d] is j from ceil(2 c + 79.5) to floor(2 d + 79.5).
"""
import math
import unittest

import numpy as np
import torch

from bev import cache
from bev import grid as G
from bev import occupancy as O
from bev.train_world import collate, mirror, sparse_record, to_device
from bev.world_model import HybridBevWorldPlanner, OccupancyForecaster, cv_prior


def cells(rows, cols):
    out = np.zeros((G.ROWS, G.COLS), bool)
    out[rows[0]:rows[1] + 1, cols[0]:cols[1] + 1] = True
    return out


def cv_prior_cell_by_cell(grid, steps=G.FUTURE_STEPS, step_s=G.FUTURE_STEP_S):
    """The first cv_prior: the occupied cells listed, then each one moved (the reference)."""
    b_, _, rows, cols = grid.shape
    out = torch.zeros(b_, steps, 2, rows, cols, dtype=grid.dtype)
    b, i, j = (grid[:, 8:12].amax(1) > 0.5).nonzero(as_tuple=True)
    heavy = grid[:, 9:11].amax(1)[b, i, j] > 0.5
    vx = grid[b, 12, i, j].float() * G.SPEED_SCALE
    vy = grid[b, 13, i, j].float() * G.SPEED_SCALE
    t = step_s * torch.arange(1, steps + 1, dtype=torch.float32)[:, None]
    ni = torch.floor((G.X_MIN + G.CELL * (i.float() + 0.5) + vx * t - G.X_MIN) / G.CELL).long()
    nj = torch.floor((G.Y_MIN + G.CELL * (j.float() + 0.5) + vy * t - G.Y_MIN) / G.CELL).long()
    k = torch.arange(steps)[:, None].expand_as(ni)
    bb = b[None].expand_as(ni)
    ok = (ni >= 0) & (ni < rows) & (nj >= 0) & (nj < cols)
    out[bb[ok], k[ok], 0, ni[ok], nj[ok]] = 1.0
    ok &= heavy[None]
    out[bb[ok], k[ok], 1, ni[ok], nj[ok]] = 1.0
    return out


def car(x, y, yaw, v, a=0.0, kind=0, length=4.0, width=2.0, oid=1):
    return [x, y, yaw, v, length, width, a, kind, oid]


class MeasureTest(unittest.TestCase):
    def test_iou_and_corridor_counts_on_hand_made_grids(self):
        truth = np.zeros((2, G.ROWS, G.COLS), bool)
        pred = np.zeros_like(truth)
        known = np.ones_like(truth)
        truth[0, 10, 10:16] = True          # 6 cells
        pred[0, 10, 14:18] = True           # 4 cells, 2 shared
        truth[1, 50, 50:53] = True          # 3 cells
        known[1, 50, 52] = False            # one truth cell not known
        pred[1, 60, 60] = True              # 1 wrong cell
        inter, union = O.iou_counts(pred, truth, known)
        self.assertEqual(inter.tolist(), [2, 0])
        self.assertEqual(union.tolist(), [8, 3])
        corridor = np.zeros((G.ROWS, G.COLS), bool)
        corridor[10, 12:18] = True          # truth 12..15 inside (4), pred 14..17 inside (4)
        corridor[50, 50:53] = True
        occ, miss, false = O.corridor_counts(pred, truth, known, corridor)
        self.assertEqual(occ.tolist(), [4, 2])
        self.assertEqual(miss.tolist(), [2, 2])
        self.assertEqual(false.tolist(), [2, 0])

    def test_corridor_is_the_path_capsule_on_to_the_front_bumper(self):
        # Straight path to x = 10 at 6 s (the 8 s point is left out), width 2.0, front 4.66 m.
        sample = {"ego": {"size": {"width_m": 2.0, "front_m": 4.66, "rear_m": 2.29, "length_m": 6.95}},
                  "future": [[2.0, 10 / 3, 0, 0, 5, 0], [4.0, 20 / 3, 0, 0, 5, 0], [6.0, 10.0, 0, 0, 5, 0],
                             [8.0, 30.0, 0, 0, 5, 0]]}
        m = O.corridor_mask(sample)
        # Rows 80..108 (centres 0.25..14.25) x columns 78..81 (|y| <= 0.75): 116. Rear cap: row 79
        # (x -0.25) all 4, row 78 (x -0.75) the two with |y| 0.25. Front cap at 14.66: row 109
        # (14.75) all 4, row 110 (15.25: dx 0.59, |y| 0.75 -> 0.95) all 4.
        self.assertEqual(int(m.sum()), 130)
        self.assertTrue(m[80:109, 78:82].all())
        self.assertEqual(m[78].nonzero()[0].tolist(), [79, 80])
        self.assertEqual(int(m[110].sum()), 4)
        self.assertFalse(m[111].any())
        self.assertFalse(m[:, 77].any() or m[:, 82].any())


class PredictorTest(unittest.TestCase):
    def test_constant_velocity_moves_a_box_along_its_heading(self):
        sample = {"objects": [car(10.0, 0.0, 0.0, 10.0), car(10.0, 0.0, math.pi / 2, 4.0, oid=2)]}
        occ = O.constant_velocity(sample)
        # 1 s: the first at (20, 0): x 18..22 -> rows 116..123, y -1..1 -> cols 78..81; the second
        # at (10, 4) lengthwise along y: x 9..11 -> rows 98..101, y 2..6 -> cols 84..91.
        want = cells((116, 123), (78, 81)) | cells((98, 101), (84, 91))
        self.assertTrue(((occ[O.horizon_index(1.0), 0] > 0.5) == want).all())
        # 2 s: (30, 0) -> rows 136..143; (10, 8) -> cols 92..99.
        want = cells((136, 143), (78, 81)) | cells((98, 101), (92, 99))
        self.assertTrue(((occ[O.horizon_index(2.0), 0] > 0.5) == want).all())
        self.assertFalse(occ[:, 1].any())   # a car is not heavy

    def test_line_predictor_follows_a_junction_curve_the_car_heads_into(self):
        # Curve from (5, 0) on to (20, 0), left to (20, 20); the car at the origin heading +x at 5 m/s.
        line = {"kind": "junction", "pts": [[5, 0], [20, 0], [20, 20]]}
        sample = {"objects": [car(0.0, 0.0, 0.0, 5.0)], "scene_lines": [line]}
        occ = O.line_predictor(sample)
        # 6 s: 30 m along: 10 m up the left leg, box (20, 10) along y: rows 118..121, cols 96..103.
        self.assertTrue(((occ[O.horizon_index(6.0), 0] > 0.5) == cells((118, 121), (96, 103))).all())
        # Without the curve it is constant velocity: (30, 0) -> rows 136..143, cols 78..81.
        occ = O.line_predictor({"objects": sample["objects"]})
        self.assertTrue(((occ[O.horizon_index(6.0), 0] > 0.5) == cells((136, 143), (78, 81))).all())
        # A curve heading the other way is not taken.
        back = {"kind": "junction", "pts": [[20, 0], [5, 0]]}
        self.assertEqual(len(O.branches(O._rows(sample)[0], O.junction_lines({"scene_lines": [back]}))), 0)

    def test_line_predictor_standing_launch_parked_held_and_braking(self):
        times = (2.0, 6.0)
        # Standing car: stays and launches at 1.5 m/s^2 (2 s: 3 m; 6 s: 27 m, under 13.9 m/s).
        hyps = O.line_hypotheses(O._rows({"objects": [car(0, 0, 0, 0.0)]}), [], times)
        self.assertEqual(len(hyps), 2)
        self.assertEqual([round(p[0], 6) for p in hyps[0][1]], [0, 0])
        self.assertEqual([round(p[0], 6) for p in hyps[1][1]], [3.0, 27.0])
        # Parked: standing only.
        self.assertEqual(len(O.line_hypotheses(O._rows({"objects": [car(0, 0, 0, 0.0, kind=3)]}), [], times)), 1)
        # Queued: 5 m gap to a standing car ahead (centres 9 m apart, lengths 4): no launch for the rear one.
        rows = O._rows({"objects": [car(0, 0, 0, 0.0, oid=1), car(9, 0, 0, 0.0, oid=2)]})
        hyps = O.line_hypotheses(rows, [], times)
        self.assertEqual(sorted(k for k, _ in hyps), [0, 1, 1])
        # Braking at 2 m/s^2 from 10 m/s: stops after 25 m at 5 s. 2 s: 16 m; 6 s: 25 m.
        hyps = O.line_hypotheses(O._rows({"objects": [car(0, 0, 0, 10.0, a=-2.0)]}), [], times)
        self.assertEqual([[round(p[0], 6) for p in h[1]] for h in hyps], [[20.0, 60.0], [16.0, 25.0]])


class ForecasterTest(unittest.TestCase):
    def test_cv_prior_moves_each_box_by_its_velocity_channel(self):
        grid = torch.zeros(1, len(G.CHANNELS), G.ROWS, G.COLS)
        grid[0, 8, 96:104, 78:82] = 1.0     # a car at (10, 0), 4 x 2 m, 10 m/s along x
        grid[0, 12, 96:104, 78:82] = 10.0 / G.SPEED_SCALE
        grid[0, 10, 40:44, 120:136] = 1.0   # a trailer at x -19..-18, y 20..28, 2 m/s along -y
        grid[0, 13, 40:44, 120:136] = -2.0 / G.SPEED_SCALE
        p = cv_prior(grid)
        self.assertEqual(tuple(p.shape), (1, G.FUTURE_STEPS, 2, G.ROWS, G.COLS))
        # 1 s: the car 10 m on (rows 116..123), the trailer 2 m to the right (cols 116..131).
        want = cells((116, 123), (78, 81)) | cells((40, 43), (116, 131))
        self.assertTrue(np.array_equal(p[0, O.horizon_index(1.0), 0].numpy() > 0.5, want))
        self.assertTrue(np.array_equal(p[0, O.horizon_index(1.0), 1].numpy() > 0.5, cells((40, 43), (116, 131))))
        # 0.5 s: the trailer 1 m (2 columns); 6 s: the car 60 m on, rows 216..223.
        self.assertTrue(np.array_equal(p[0, 0, 1].numpy() > 0.5, cells((40, 43), (118, 133))))
        self.assertTrue(np.array_equal(p[0, O.horizon_index(6.0), 0, :, 78:82].numpy().nonzero()[0][[0, -1]], [216, 223]))

    def test_cv_prior_equals_moving_the_occupied_cells_one_by_one(self):
        g = torch.Generator().manual_seed(3)
        grid = torch.zeros(3, len(G.CHANNELS), G.ROWS, G.COLS)
        grid[:, 8:12] = (torch.rand(3, 4, G.ROWS, G.COLS, generator=g) < 0.01).float()
        grid[:, 12:14] = (torch.rand(3, 2, G.ROWS, G.COLS, generator=g) - 0.5) * 6     # up to 60 m/s: many leave the grid
        grid[2] = 0.0
        want = cv_prior_cell_by_cell(grid)
        self.assertGreater(int(want[:, :, 1].sum()), 1000)
        self.assertTrue(torch.equal(cv_prior(grid), want))

    def test_the_training_batch_decodes_to_the_cache_reader_arrays(self):
        rng = np.random.default_rng(4)
        recs = []
        for _ in range(2):
            inputs = (rng.random((len(G.CHANNELS), G.ROWS, G.COLS)) < 0.02).astype(np.float32)
            for occ, vx in cache.OBJECT_FRAMES:
                inputs[vx:vx + 2] = rng.normal(0, 1, (2, G.ROWS, G.COLS)).astype(np.float16) * inputs[occ:occ + 4].any(0)
            target = np.zeros((G.FUTURE_STEPS, 4, G.ROWS, G.COLS), np.float32)
            target[:, :2] = rng.random((G.FUTURE_STEPS, 2, G.ROWS, G.COLS)) < 0.01
            target[:, 2:] = rng.normal(0, 1, (G.FUTURE_STEPS, 2, G.ROWS, G.COLS)).astype(np.float16) * target[:, :1]
            known = (rng.random((G.FUTURE_STEPS, G.ROWS, G.COLS)) < 0.9).astype(np.float32)
            recs.append(cache.pack(inputs, target, known))
        x, target, known, _ = to_device(collate([(*sparse_record(b), (0, k)) for k, b in enumerate(recs)]), torch.device("cpu"))
        for r, blob in enumerate(recs):
            want = cache.unpack(blob)
            self.assertTrue(np.array_equal(x[r].numpy(), want[0]))
            self.assertTrue(np.array_equal(target[r].numpy(), want[1]))
            self.assertTrue(np.array_equal(known[r].numpy(), want[2]))

    def test_mirror_puts_a_left_box_moving_left_on_the_right_moving_right(self):
        x = torch.zeros(2, len(G.CHANNELS), G.ROWS, G.COLS)
        target = torch.zeros(2, G.FUTURE_STEPS, 4, G.ROWS, G.COLS)
        known = torch.ones(2, G.FUTURE_STEPS, G.ROWS, G.COLS)
        # y 4..6 m is columns 88..91; mirrored, y -6..-4 is columns 68..71.
        x[:, 8, 100:108, 88:92] = 1.0
        x[:, 13, 100:108, 88:92] = 0.1
        target[:, 0, 0, 100:108, 88:92] = 1.0
        target[:, 0, 3, 100:108, 88:92] = 0.1
        known[:, 0, 0, 0] = 0.0
        mx, mt, mk = mirror(x, target, known, torch.tensor([True, False]))
        self.assertTrue(torch.equal(mx[1], x[1]) and torch.equal(mt[1], target[1]))
        self.assertEqual(mx[0, 8].nonzero()[:, 1].unique().tolist(), [68, 69, 70, 71])
        self.assertTrue(torch.all(mx[0, 13, 100:108, 68:72] == -0.1))
        self.assertTrue(torch.all(mt[0, 0, 3, 100:108, 68:72] == -0.1))
        self.assertEqual(float(mk[0, 0, 0, G.COLS - 1]), 0.0)

    def test_shapes_and_the_encoder_loads_into_the_planner(self):
        torch.manual_seed(0)
        model = OccupancyForecaster(d_model=32, mixer_layers=2, heads=4, c_full=8).eval()
        with torch.no_grad():
            occ, vel = model(torch.zeros(2, len(G.CHANNELS), G.ROWS, G.COLS))
        self.assertEqual(tuple(occ.shape), (2, G.FUTURE_STEPS, 2, G.ROWS, G.COLS))
        self.assertEqual(tuple(vel.shape), (2, G.FUTURE_STEPS, 2, G.ROWS, G.COLS))
        planner = HybridBevWorldPlanner(d_model=32)
        shared = {k: v for k, v in model.state_dict().items() if k.startswith("encoder_a.")}
        missing, unexpected = planner.load_state_dict(shared, strict=False)
        self.assertEqual(unexpected, [])
        self.assertFalse(any(k.startswith("encoder_a.") for k in missing))
        self.assertTrue(torch.equal(planner.encoder_a.s2[0].conv.weight, model.encoder_a.s2[0].conv.weight))


if __name__ == "__main__":
    unittest.main()
