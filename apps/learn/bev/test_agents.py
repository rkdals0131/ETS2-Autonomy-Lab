"""Hand-worked checks of the per-vehicle trajectory tensors, measures, rasteriser, loss and network.

    .venv-cuda/Scripts/python -m unittest bev.test_agents -v

검증 수준: 구성요소 시험  [agents](agents.py) [agent_net](agent_net.py) [train_agents](train_agents.py)
"""
import math
import pathlib
import unittest

import numpy as np
import torch

from bev import agents as AG
from bev import grid as G
from bev.agent_net import AgentForecaster, INPUTS, agent_weights, loss_fn, nearest, target_mask
from bev.train_agents import at_thresholds, pick_thresholds, threshold_counts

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
        """유효한 시점만 사용해 평균 및 최종 위치 오차 계산"""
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
        """정지 차량과 등속 차량의 미래 위치 구분"""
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
        """저속 구간에서 진행 방향 유지"""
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
        """차량 한 대의 직사각형이 차지하는 격자 범위"""
        g = self.one([[[[10.0, 0.0]]]], [[1.0]], [[10.0, 0.0, 0.0]])
        rows, cols = np.nonzero(g > 0.5)
        self.assertEqual(len(rows), 32)
        self.assertEqual((rows.min(), rows.max(), cols.min(), cols.max()), (96, 103, 78, 81))

    def test_mode_probabilities_add_within_an_agent(self):
        # modes at x = 10 (0.7) and x = 11 (0.3, moved 1 m along +x so still heading +x): rows 96-103 and 98-105
        """한 차량의 여러 경로가 겹칠 때 확률 합산"""
        g = self.one([[[[10.0, 0.0]], [[11.0, 0.0]]]], [[0.7, 0.3]], [[10.0, 0.0, 0.0]])
        np.testing.assert_allclose(g[96:98, 78:82], 0.7, atol=1e-6)
        np.testing.assert_allclose(g[98:104, 78:82], 1.0, atol=1e-6)
        np.testing.assert_allclose(g[104:106, 78:82], 0.3, atol=1e-6)
        self.assertEqual(int((g > 0.5).sum()), 32)
        self.assertEqual(int((g > 0.25).sum()), 40)
        self.assertEqual(int((g > 0).sum()), 40)

    def test_agents_take_the_largest(self):
        """서로 다른 차량은 최대 점유 확률 선택"""
        two_agents = self.one([[[[10.0, 0.0]]], [[[10.0, 0.0]]]], [[0.4], [0.4]], [[10.0, 0.0, 0.0], [10.0, 0.0, 0.0]])
        two_modes = self.one([[[[10.0, 0.0]], [[10.0, 0.0]]]], [[0.4, 0.4]], [[10.0, 0.0, 0.0]])
        np.testing.assert_allclose(two_agents[96:104, 78:82], 0.4, atol=1e-6)
        np.testing.assert_allclose(two_modes[96:104, 78:82], 0.8, atol=1e-6)

    def test_true_future_lands_on_the_target(self):
        """실제 미래 위치를 그린 격자와 학습 목표 비교"""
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
        """관측 차량 순번과 미래 정답 연결"""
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
        """지도 선분 분할과 차량 기준 좌표 변환"""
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
        """가장 가까운 예측 경로의 회귀 손실 분리"""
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

    def test_moving_weight(self):
        # one mode each, so the classification term is 0:
        #   0 standing at (0, 0), valid 0.5-3.0 s only (garbage after), off by 0.5 m in x: smooth L1 0.125
        #   1 moving 10 m/s along x (60 m by 6 s), off by 2 m in x: 2 - 0.5 = 1.5
        #   2 creeping 0.25 m/s (1.5 m by 6 s, under 2 m: not moving), off by 1 m in y: 0.5
        """이동 차량 가중치가 손실과 평가 지표에 미치는 영향 구분"""
        t = torch.tensor(T, dtype=torch.float32)
        fut = torch.zeros(1, 3, 12, 2)
        fut[0, 0, 6:] = 500.0
        fut[0, 1, :, 0] = 10.0 * t
        fut[0, 2, :, 0] = 0.25 * t
        fmask = torch.ones(1, 3, 12, dtype=torch.bool)
        fmask[0, 0, 6:] = False
        traj = (fut + torch.tensor([[[0.5, 0.0]], [[2.0, 0.0]], [[0.0, 1.0]]]))[:, :, None]
        pose = torch.zeros(1, 3, 3)
        tm = torch.ones(1, 3, dtype=torch.bool)
        w = agent_weights(pose, fut, fmask, tm, moving_weight=3.0)
        torch.testing.assert_close(w, torch.tensor([[1.0, 3.0, 1.0]]))
        logits = torch.zeros(1, 3, 1)
        loss, (reg, cls, ade) = loss_fn(traj, logits, fut, fmask, tm)
        self.assertAlmostEqual(float(loss), (0.125 + 1.5 + 0.5) / 3, places=6)
        loss, (reg, cls, ade) = loss_fn(traj, logits, fut, fmask, tm, weight=w)
        self.assertAlmostEqual(float(loss), (0.125 + 3 * 1.5 + 0.5) / 5, places=6)
        self.assertAlmostEqual(float(cls), 0.0, places=6)
        self.assertAlmostEqual(float(ade), (0.5 + 2.0 + 1.0) / 3, places=6)      # minADE stays per agent
        torch.testing.assert_close(agent_weights(pose, fut, fmask, tm), tm.float())

    def two_modes(self):
        """A standing agent, mode 0 on it (ADE 0) and mode 1 1 m off (ADE 1), logits (2, 0)."""
        fut = torch.zeros(1, 1, 12, 2)
        traj = torch.stack([fut[0, 0], fut[0, 0] + torch.tensor([1.0, 0.0])])[None, None]
        return traj, torch.tensor([[[2.0, 0.0]]]), fut, torch.ones(1, 1, 12, dtype=torch.bool), torch.ones(1, 1, dtype=torch.bool)

    def test_soft_mode_target(self):
        """경로별 거리 차이에 따른 분류 목표 확률"""
        traj, logits, fut, fmask, tm = self.two_modes()
        ls0, ls1 = -math.log(1 + math.exp(-2.0)), -2.0 - math.log(1 + math.exp(-2.0))    # log-softmax of (2, 0)
        _, (_, cls, _) = loss_fn(traj, logits, fut, fmask, tm)
        self.assertAlmostEqual(float(cls), -ls0, places=5)
        p0 = 1.0 / (1.0 + math.exp(-1.0))                                                # exp(-0 / 1) : exp(-1 / 1)
        _, (_, cls, _) = loss_fn(traj, logits, fut, fmask, tm, cls_temp=1.0)
        self.assertAlmostEqual(float(cls), -(p0 * ls0 + (1 - p0) * ls1), places=5)
        _, (_, cls, _) = loss_fn(traj, logits, fut, fmask, tm, smoothing=0.2)            # target (0.9, 0.1)
        self.assertAlmostEqual(float(cls), -(0.9 * ls0 + 0.1 * ls1), places=5)

    def test_soft_target_leaves_tied_modes_alone(self):
        # three modes 0.3 m off in different directions: equal ADE, so the winner is an arbitrary index
        """오차가 같은 후보 사이에서 분류 편향 방지"""
        fut = torch.zeros(1, 1, 12, 2)
        traj = torch.stack([fut[0, 0] + torch.tensor(o) for o in ([0.3, 0.0], [-0.3, 0.0], [0.0, 0.3])])[None, None]
        fmask, tm = torch.ones(1, 1, 12, dtype=torch.bool), torch.ones(1, 1, dtype=torch.bool)
        for temp, grad in ((0.0, [1 / 3 - 1, 1 / 3, 1 / 3]), (1.0, [0.0, 0.0, 0.0])):
            logits = torch.zeros(1, 1, 3, requires_grad=True)
            loss, (_, cls, _) = loss_fn(traj, logits, fut, fmask, tm, cls_temp=temp)
            loss.backward()
            torch.testing.assert_close(logits.grad[0, 0], torch.tensor(grad), atol=1e-6, rtol=0)
            self.assertAlmostEqual(float(cls), math.log(3.0), places=5)


class Thresholds(unittest.TestCase):
    # thresholds 0.1, 0.25, 0.5 on two samples of 1 x 12 cells, 2 future steps, every cell known.
    # sample a: cells 0-3 a standing car (occupied now, truth at both steps, p 0.9); cells 4-5 fresh,
    #   truth at step 0 only, p 0.2 there; cells 6-8 occupied now, empty in truth, p 0.3 at step 1.
    # sample b (all fresh), step 1: cells 0-1 truth with p 0.3, cell 2 empty with p 0.3, cells 3-4 empty with p 0.15.
    # step 0, all / new (fresh) cells:  0.1: 6/6, 2/2   0.25: 4/6, 0/2   0.5: 4/6, 0/2
    # step 1:                           0.1: 6/12, 2/5  0.25: 6/10, 2/3  0.5: 4/6, 0/2
    THR = (0.1, 0.25, 0.5)

    def counts(self):
        out = []
        for s in ("a", "b"):
            p, truth = np.zeros((2, 1, 12)), np.zeros((2, 1, 12))
            fresh = np.ones((1, 12), bool)
            if s == "a":
                truth[:, 0, 0:4], p[:, 0, 0:4] = 1.0, 0.9
                truth[0, 0, 4:6], p[0, 0, 4:6] = 1.0, 0.2
                p[1, 0, 6:9] = 0.3
                fresh[0, 0:4] = fresh[0, 6:9] = False
            else:
                truth[1, 0, 0:2] = 1.0
                p[1, 0, 0:3] = 0.3
                p[1, 0, 3:5] = 0.15
            out.append(threshold_counts(p, truth, np.ones_like(truth), fresh, thresholds=self.THR))
        return np.stack(out, 1)

    def test_counts(self):
        """점유 임계값별 교집합과 오검출 집계"""
        c = self.counts().sum(1)
        np.testing.assert_array_equal(c[:, 0], [[6, 6], [4, 6], [4, 4]])        # intersections (threshold, step)
        np.testing.assert_array_equal(c[:, 1], [[6, 12], [6, 10], [6, 6]])      # unions
        np.testing.assert_array_equal(c[:, 5], [[2, 2], [0, 2], [0, 0]])
        np.testing.assert_array_equal(c[:, 6], [[2, 5], [2, 3], [2, 2]])

    def test_rules(self):
        """평가 지표에 따라 임계값 선택"""
        c = self.counts()
        # mean IoU over the steps: 0.1: (1 + 0.5) / 2 = 0.75, 0.25: (0.667 + 0.6) / 2 = 0.633, 0.5: 0.667
        self.assertEqual(pick_thresholds(c, "mean_iou", [0, 1]), [0, 0])
        self.assertEqual(pick_thresholds(c, "iou", [0, 1]), [0, 2])
        self.assertEqual(pick_thresholds(c, "new_iou", [0, 1]), [0, 1])
        picked = at_thresholds(c, [0, 2]).sum(0)
        np.testing.assert_array_equal(picked[[0, 1, 5, 6]], [[6, 4], [6, 6], [2, 0], [2, 2]])

    def test_ties_take_the_lowest_threshold(self):
        """점수가 같을 때 더 낮은 임계값 선택"""
        c = np.zeros((3, 1, 7, 1), int)
        c[:, 0, 5, 0], c[:, 0, 6, 0] = [1, 2, 2], [2, 4, 4]                          # new IoU 0.5 at every threshold
        self.assertEqual(pick_thresholds(c, "new_iou", [0]), [0])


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
        """잔차가 없으면 모든 후보가 자차 기준 등속 궤적을 재현"""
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

    def test_dropout_acts_only_in_training(self):
        """드롭아웃을 학습 중에만 적용"""
        torch.manual_seed(0)
        plain = AgentForecaster(d=32, layers=1, heads=4, modes=3, neighbours=4)
        drop = AgentForecaster(d=32, layers=1, heads=4, modes=3, neighbours=4, dropout=0.5)
        drop.load_state_dict(plain.state_dict())                 # the same parameters: checkpoints load either way
        b = arc_batch([0.1, -0.2])
        x = [b[k] for k in INPUTS]
        plain.eval()
        drop.eval()
        with torch.no_grad():
            torch.testing.assert_close(drop(*x)[0], plain(*x)[0])
            drop.train()
            self.assertGreater(float((drop(*x)[0] - plain(*x)[0]).abs().max()), 1e-3)

    def test_learns_turning_vehicles(self):
        # constant velocity is off by tens of metres at 6 s on these arcs (w = 0.2: |(60, 0) - (46.6, 31.9)| = 34.6 m)
        """회전 궤적 학습 후 위치 오차 감소"""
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


def tied_map_scene(seed=0, agents=8, tokens=AG.M_MAX):
    """Agents among map tokens that come in groups of four at the same pose with different attributes
    (a lane chunk and its scene lines share their points), so the neighbour cut falls inside a group."""
    g = torch.Generator().manual_seed(seed)
    b = {"a_feat": torch.randn(1, agents, AG.AGENT_F, generator=g) * 0.3,
         "a_pose": torch.cat([torch.rand(1, agents, 2, generator=g) * 60 - 30, torch.rand(1, agents, 1, generator=g) * 6 - 3], -1),
         "a_mask": torch.ones(1, agents, dtype=torch.bool),
         "m_pts": torch.randn(1, tokens, AG.MAP_POINTS, AG.MAP_PT_F, generator=g) * 0.5,
         "m_pmask": torch.ones(1, tokens, AG.MAP_POINTS, dtype=torch.bool),
         "m_attr": torch.zeros(1, tokens, AG.MAP_ATTR_F),
         "m_pose": (torch.rand(1, tokens // 4, 3, generator=g) * 80 - 40).repeat_interleave(4, 1),
         "m_mask": torch.ones(1, tokens, dtype=torch.bool)}
    b["m_attr"][0, torch.arange(tokens), torch.arange(tokens) % 4] = 1.0
    b["a_mask"][0, -2:] = False
    b["m_mask"][0, -16:] = False
    return b


class Neighbours(unittest.TestCase):
    def test_equal_distances_take_the_lower_index(self):
        """같은 거리의 이웃을 결정론적으로 선택"""
        d2 = torch.tensor([[4.0, 1.0, 9.0, 1.0, 1.0, math.inf]])
        dist, nbr = nearest(d2, 2)
        self.assertEqual(nbr.tolist(), [[1, 3]])
        self.assertEqual(dist.tolist(), [[1.0, 1.0]])
        self.assertEqual(nearest(d2, 5)[1].tolist(), [[1, 3, 4, 0, 2]])

    def test_onnx_matches_torch_with_tied_map_tokens(self):
        """거리가 같은 지도 입력에서 ONNX와 PyTorch 출력 비교"""
        import tempfile
        import onnxruntime as ort
        from bev import agents_onnx
        torch.manual_seed(0)
        net = AgentForecaster(d=32, layers=1, heads=4, modes=3, neighbours=6).eval()
        b = tied_map_scene()
        feed = {k: b[k].numpy() for k in INPUTS}
        with tempfile.TemporaryDirectory() as tmp:
            path = agents_onnx.export(net, pathlib.Path(tmp) / "t.onnx", feed, {"contract": "test"})
            traj, logits = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"]).run(None, feed)
        with torch.no_grad():
            tt, tl = net(*[b[k] for k in INPUTS])
        valid = feed["a_mask"]
        self.assertLess(float(np.abs(traj - tt.numpy())[valid].max()), 1e-4)
        self.assertLess(float(np.abs(logits - tl.numpy())[valid].max()), 1e-4)


if __name__ == "__main__":
    unittest.main()
