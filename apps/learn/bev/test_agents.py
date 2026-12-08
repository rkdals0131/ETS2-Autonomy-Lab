"""Hand-worked checks of the per-vehicle trajectory tensors, measures, rasteriser, loss and network.

    .venv-cuda/Scripts/python -m unittest bev.test_agents -v
"""
import math
import unittest

import numpy as np
import torch

from bev import agents as AG
from bev import grid as G
from bev.agent_net import AgentForecaster, INPUTS, loss_fn, target_mask

T = AG.TIMES


def straight_sample():
    """Car 7 at (20, -3) heading +x at 10 m/s; car 8 at (5, 2) heading +y at 4 m/s; a kind-9 object."""
    return {
        "ego": {"v": 3.0, "a": 0.0, "yaw_rate": 0.0, "size": {"length_m": 6.95, "width_m": 2.5}},
        "objects": [[20.0, -3.0, 0.0, 10.0, 4.5, 1.8, 0.0, 0, 7],
                    [5.0, 2.0, math.pi / 2, 4.0, 4.0, 2.0, 0.0, 0, 8],
                    [30.0, 10.0, 0.0, 0.0, 4.0, 2.0, 0.0, 9, 9]],
        "objects_past": {"7": [[-1.0, 10.0, -3.0, 0.0, 10.0], [-0.5, 15.0, -3.0, 0.0, 10.0]],
                         "8": [[-0.5, 5.0, 0.0, math.pi / 2, 4.0]]},
        "objects_future": {"7": [[t, 20.0 + 10.0 * t, -3.0, 0.0, 10.0] for t in T],
                           "8": [[t, 5.0, 2.0 + 4.0 * t, math.pi / 2, 4.0] for t in T[:6]]},
        "objects_future_info": {"7": [4.5, 1.8, 0], "8": [4.0, 2.0, 0]},
    }


class Measures(unittest.TestCase):
    def test_displacement(self):
        truth = np.stack([np.arange(1, 13, dtype=float), np.zeros(12)], -1)
        a = truth + [0.0, 3.0]                      # 3 m to the side everywhere
        b = truth.copy()
        b[-1] += [3.0, 4.0]                         # 5 m off at 6 s only
        ade, fde = AG.displacement(np.stack([a, b]), truth, np.ones(12, bool))
        np.testing.assert_allclose(ade, [3.0, 5.0 / 12.0])
        np.testing.assert_allclose(fde, [3.0, 5.0])
        mask = np.ones(12, bool)
        mask[-1] = False
        ade, fde = AG.displacement(np.stack([a, b]), truth, mask)
        np.testing.assert_allclose(ade, [3.0, 0.0])
        self.assertTrue(np.isnan(fde).all())

    def test_constant_velocity(self):
        pose = np.array([[5.0, 2.0, math.pi / 2], [0.0, 0.0, 0.0]])
        feat = np.zeros((2, AG.AGENT_F))
        feat[0, 12] = 0.4                           # 4 m/s
        feat[1, 12] = -0.3                          # a negative speed is held at 0
        cv = AG.constant_velocity(pose, feat)
        self.assertEqual(cv.shape, (2, 1, 12, 2))
        np.testing.assert_allclose(cv[0, 0, 1], [5.0, 6.0], atol=1e-9)      # t = 1.0 s
        np.testing.assert_allclose(cv[0, 0, -1], [5.0, 26.0], atol=1e-9)    # t = 6.0 s
        np.testing.assert_allclose(cv[1, 0], 0.0, atol=1e-12)

    def test_headings(self):
        path = np.array([[0.0, 0.0], [0.1, 0.0], [0.1, 1.0], [0.1, 1.1]])
        h = AG.headings(path, 0.3)
        # 0.1 m < 0.25 m: keeps 0.3; then from (0, 0) to (0.1, 1.0); then 0.1 m again: kept
        np.testing.assert_allclose(h, [0.3, 0.3, math.atan2(1.0, 0.1), math.atan2(1.0, 0.1)])


class Raster(unittest.TestCase):
    # a 4 x 2 m box at (10, 0), heading +x: centres x 8.25 .. 11.75 (rows 96-103), y -0.75 .. 0.75 (cols 78-81)
    def one(self, traj, prob, poses):
        n = len(poses)
        box = np.tile([4.0, 2.0, 0.0], (n, 1))
        return AG.rasterize_modes(np.asarray(traj, float), np.asarray(prob, float), np.asarray(poses, float), box, np.ones(n, bool))[0]

    def test_single_box_cells(self):
        g = self.one([[[[10.0, 0.0]]]], [[1.0]], [[10.0, 0.0, 0.0]])
        rows, cols = np.nonzero(g > 0.5)
        self.assertEqual(len(rows), 32)
        self.assertEqual((rows.min(), rows.max(), cols.min(), cols.max()), (96, 103, 78, 81))

    def test_mode_probabilities_add_within_an_agent(self):
        # modes at x = 10 (0.7) and x = 11 (0.3, moved 1 m along +x so still heading +x): rows 96-103 and 98-105
        g = self.one([[[[10.0, 0.0]], [[11.0, 0.0]]]], [[0.7, 0.3]], [[10.0, 0.0, 0.0]])
        np.testing.assert_allclose(g[96:98, 78:82], 0.7, atol=1e-6)
        np.testing.assert_allclose(g[98:104, 78:82], 1.0, atol=1e-6)
        np.testing.assert_allclose(g[104:106, 78:82], 0.3, atol=1e-6)
        self.assertEqual(int((g > 0.5).sum()), 32)
        self.assertEqual(int((g > 0.25).sum()), 40)
        self.assertEqual(int((g > 0).sum()), 40)

    def test_agents_take_the_largest(self):
        two_agents = self.one([[[[10.0, 0.0]]], [[[10.0, 0.0]]]], [[0.4], [0.4]], [[10.0, 0.0, 0.0], [10.0, 0.0, 0.0]])
        two_modes = self.one([[[[10.0, 0.0]], [[10.0, 0.0]]]], [[0.4, 0.4]], [[10.0, 0.0, 0.0]])
        np.testing.assert_allclose(two_agents[96:104, 78:82], 0.4, atol=1e-6)
        np.testing.assert_allclose(two_modes[96:104, 78:82], 0.8, atol=1e-6)

    def test_true_future_lands_on_the_target(self):
        s = straight_sample()
        arr, _ = AG.tensorize(s)
        target, _ = G.rasterize_target(s)
        traj = arr["fut"][:, None].astype(float)
        p = AG.rasterize_modes(traj, np.ones((AG.A_MAX, 1)), arr["a_pose"], arr["a_box"], arr["a_mask"] & arr["fmask"].all(-1))
        car7 = (target[:, 0] > 0.5)
        # car 8's record ends at 3.0 s, so only car 7 is predicted at every step; it is alone in frames 7-12
        np.testing.assert_array_equal(p[6:] > 0.5, car7[6:])


class Tensors(unittest.TestCase):
    def test_slots_features_and_truth(self):
        arr, stats = AG.tensorize(straight_sample())
        self.assertEqual(stats["agents"], 2)                   # the kind-9 object is not an agent
        self.assertEqual(int(arr["a_mask"].sum()), 3)          # ego + 2
        self.assertEqual(arr["a_box"][0, 2], AG.EGO_KIND)
        self.assertFalse(arr["fmask"][0].any())
        # slot 1: car 8 at (5, 2) is inside the grid and nearer the ego than car 7 (both inside: by distance)
        np.testing.assert_allclose(arr["a_pose"][1], [5.0, 2.0, math.pi / 2], atol=1e-6)
        f8 = arr["a_feat"][1]
        np.testing.assert_allclose(f8[0:6], 0.0)               # no t - 1.0 s pose
        np.testing.assert_allclose(f8[6:12], [-0.2, 0.0, 1.0, 0.0, 0.4, 1.0], atol=1e-6)   # 2 m behind in its own frame
        np.testing.assert_allclose(f8[12], 0.4, atol=1e-6)
        self.assertEqual(int(arr["fmask"][1].sum()), 6)
        f7 = arr["a_feat"][2]
        np.testing.assert_allclose(f7[0:6], [-1.0, 0.0, 1.0, 0.0, 1.0, 1.0], atol=1e-6)
        np.testing.assert_allclose(f7[6:12], [-0.5, 0.0, 1.0, 0.0, 1.0, 1.0], atol=1e-6)
        np.testing.assert_allclose(arr["fut"][2, -1], [80.0, -3.0], atol=1e-5)
        # line: no junction lines, so straight on at the speed now, which is this truth
        np.testing.assert_allclose(arr["line_ade"][1:3], 0.0, atol=1e-5)
        self.assertTrue(np.isnan(arr["line_fde"][1]))          # car 8 has no 6.0 s point
        tm = target_mask(torch.from_numpy(arr["a_box"]), torch.from_numpy(arr["a_mask"]), torch.from_numpy(arr["fmask"]))
        self.assertEqual(tm.nonzero().flatten().tolist(), [1, 2])

    def test_map_chunks(self):
        s = {"lanes": [{"kind": "road", "on_route": True, "width_m": 3.5, "pts": [[2.0 * k, 0.0] for k in range(25)]}],
             "semaphores": [[30.0, 5.0, 1.0, 1, 2, 0.0]]}
        arr, stats = AG.tensorize(s)
        # 25 points in chunks of 10 sharing their ends: 0-9, 9-18, 18-24, then the light
        self.assertEqual(stats["map_tokens"], 4)
        self.assertEqual(sorted(arr["m_pmask"][:4].sum(1).tolist()), [1, 7, 10, 10])
        light = int(np.flatnonzero(arr["m_attr"][:4, 6])[0])
        self.assertEqual(int(arr["m_pmask"][light].sum()), 1)
        np.testing.assert_allclose(arr["m_pose"][light], [30.0, 5.0, 1.0], atol=1e-6)
        self.assertEqual(arr["m_attr"][light, len(AG.MAP_TYPES) + 2], 1.0)                 # red: must
        first = [i for i in range(4) if i != light and abs(arr["m_pose"][i, 0] - 9.0) < 1e-6]
        self.assertEqual(len(first), 1)                                                      # centroid of x 0..18
        np.testing.assert_allclose(arr["m_pts"][first[0], 0, :2], [-0.9, 0.0], atol=1e-6)   # (0, 0) is 9 m behind it


class Loss(unittest.TestCase):
    def test_winner_takes_all(self):
        fut = torch.zeros(1, 1, 12, 2)
        fut[..., 0] = torch.arange(1, 13, dtype=torch.float32)
        traj = torch.stack([fut[0, 0], fut[0, 0] + torch.tensor([2.0, 0.0])])[None, None]   # exact, 2 m off
        fmask = torch.ones(1, 1, 12, dtype=torch.bool)
        tm = torch.ones(1, 1, dtype=torch.bool)
        loss, (reg, cls, ade) = loss_fn(traj, torch.zeros(1, 1, 2), fut, fmask, tm)
        self.assertAlmostEqual(float(reg), 0.0, places=6)
        self.assertAlmostEqual(float(cls), math.log(2.0), places=6)
        self.assertAlmostEqual(float(ade), 0.0, places=6)
        loss, (reg, cls, ade) = loss_fn(traj + torch.tensor([0.5, 0.0]), torch.zeros(1, 1, 2), fut, fmask, tm)
        self.assertAlmostEqual(float(reg), 0.5 * 0.5 ** 2, places=6)                      # smooth L1, beta 1
        self.assertAlmostEqual(float(ade), 0.5, places=6)


def arc_batch(omegas, v=10.0):
    """Agents on circles at speed v and yaw rate omega (x = sin(w t) v / w, y = (1 - cos(w t)) v / w from
    (0, 0) heading +x at t = 0), their past on the same circle."""
    n = len(omegas)
    b = {"a_feat": torch.zeros(n, 2, AG.AGENT_F), "a_pose": torch.zeros(n, 2, 3), "a_mask": torch.ones(n, 2, dtype=torch.bool),
         "m_pts": torch.zeros(n, 1, AG.MAP_POINTS, AG.MAP_PT_F), "m_pmask": torch.zeros(n, 1, AG.MAP_POINTS, dtype=torch.bool),
         "m_attr": torch.zeros(n, 1, AG.MAP_ATTR_F), "m_pose": torch.zeros(n, 1, 3), "m_mask": torch.zeros(n, 1, dtype=torch.bool),
         "a_box": torch.tensor([[0.0, 0.0, -1.0], [4.0, 2.0, 0.0]]).repeat(n, 1, 1),
         "fut": torch.zeros(n, 2, 12, 2), "fmask": torch.zeros(n, 2, 12, dtype=torch.bool)}
    b["a_feat"][:, 0, 17 + AG.KIND_SLOT[AG.EGO_KIND]] = 1.0
    b["a_pose"][:, 0] = torch.tensor([-30.0, 0.0, 0.0])
    t = torch.tensor(T, dtype=torch.float32)
    for i, w in enumerate(omegas):
        r = v / w
        b["fut"][i, 1, :, 0] = r * torch.sin(w * t)
        b["fut"][i, 1, :, 1] = r * (1 - torch.cos(w * t))
        b["fmask"][i, 1] = True
        f = b["a_feat"][i, 1]
        for j, dt in enumerate((1.0, 0.5)):
            px, py, dyaw = r * math.sin(-w * dt), r * (1 - math.cos(-w * dt)), -w * dt
            f[6 * j:6 * j + 6] = torch.tensor([px / 10, py / 10, math.cos(dyaw), math.sin(dyaw), v / 10, 1.0])
        f[12], f[14], f[15], f[16], f[17] = v / 10, w, 0.4, 2.0 / 3, 1.0
    return b


class Network(unittest.TestCase):
    def test_zero_residual_is_constant_velocity_in_the_ego_frame(self):
        torch.manual_seed(0)
        net = AgentForecaster(d=32, layers=1, heads=4, modes=3, neighbours=4)
        torch.nn.init.zeros_(net.traj_out[-1].weight)
        b = arc_batch([0.1])
        b["a_pose"][0, 1] = torch.tensor([5.0, 2.0, math.pi / 2])
        b["a_feat"][0, 1, 12] = 0.4
        traj, logits = net(*[b[k] for k in INPUTS])
        self.assertEqual(tuple(traj.shape), (1, 2, 3, 12, 2))
        expect = torch.stack([torch.full((12,), 5.0), 2.0 + 4.0 * torch.tensor(T, dtype=torch.float32)], -1)
        for k in range(3):
            torch.testing.assert_close(traj[0, 1, k], expect, atol=1e-5, rtol=0)

    def test_learns_turning_vehicles(self):
        # constant velocity is off by tens of metres at 6 s on these arcs (w = 0.2: |(60, 0) - (46.6, 31.9)| = 34.6 m)
        torch.manual_seed(0)
        torch.set_num_threads(4)
        omegas = [-0.2, -0.1, 0.1, 0.2]
        b = arc_batch(omegas)
        net = AgentForecaster(d=32, layers=1, heads=4, modes=2, neighbours=1)
        opt = torch.optim.AdamW(net.parameters(), lr=5e-3)
        tm = target_mask(b["a_box"], b["a_mask"], b["fmask"])
        with torch.no_grad():
            _, (_, _, ade0) = loss_fn(*net(*[b[k] for k in INPUTS]), b["fut"], b["fmask"], tm)
        for _ in range(150):
            loss, (_, _, ade) = loss_fn(*net(*[b[k] for k in INPUTS]), b["fut"], b["fmask"], tm)
            opt.zero_grad()
            loss.backward()
            opt.step()
        self.assertGreater(float(ade0), 5.0)
        self.assertLess(float(ade), 1.0)


if __name__ == "__main__":
    unittest.main()
