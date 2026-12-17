"""V3의 패딩과 과거 관측에 대한 회귀 시험.

검증 수준: 통합 시험
[추론](traj/v3_driver.py) [관측](traj/v3_obs.py) [배열](../sim/src/v3_observation.hpp)
[패커](../sim/src/v3_observation.cpp) [단건 입력](../sim/src/mppi_world_capi.cpp)
"""
from pathlib import Path
import unittest

import numpy as np
import torch

from mppi.planner import warm_scenes
from traj.v3_driver import V3Driver
from traj.v3_obs import History, observe


CHECKPOINT = Path(__file__).parent/"runs/v3-stage5/v3/r0_s5/best.pt"


class DriverInput(unittest.TestCase):
    def test_recorded_history(self):
        """녹화 시각으로 이력을 선택하고 이전 궤적은 현재 좌표로 옮기며 미래 정답을 읽지 않는다."""
        old = dict(warm_scenes()[0], pose=[1., 0., 0.], stamp_s=10.02,
                   objects=[[6., 0., 0., 1., 4., 2., 0., 0, 11]])
        now = dict(old, t=.4, stamp_s=10.46, pose=[2., 0., 0.], objects_future={"11": object()})
        obs, ids = observe(now, [old], road_input=False)
        self.assertEqual(ids, ["11"])
        self.assertEqual(obs["agents"][0, 3, 0], 5.)
        self.assertEqual(obs["ego_hist"][3, 0], -1.)
        self.assertNotIn("corridor", obs)
        # 실시간 이력은 제출한 장면과 제어열 기준으로 다음 주기의 입력을 만든다.
        history = History()
        history.remember(old, [[0., 0., 0., 0., 5.], [1., 5., 0., 0., 5.]])
        live, _ = observe(now, history)
        self.assertEqual(live["prev_plan"][0, 0], 3.5)
        self.assertEqual(live["prev_valid"].sum(), 1)

    @unittest.skipUnless(torch.cuda.is_available() and CHECKPOINT.is_file(), "CUDA와 Stage 5A 가중치가 필요합니다.")
    def test_stop_and_padding(self):
        """채워진 배치와 패딩 배치에서 정지차가 있는 행만 제동하고 나머지 행의 판단을 유지한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        scene = warm_scenes()[0]
        scene["ego"].update(v=5.3/3.6, trailer=None, steer=.015, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        blocked = dict(scene, objects=[[7.30, -.2, 0., 0., 4.27, 1.78, 0., 0, 77]])
        # 같은 워커에서 분기 모드를 바꿨다가 돌아올 때도 원래 그래프의 제동 결과를 읽는다.
        engine = V3Driver(CHECKPOINT, batch_size=16, hybrid=True)
        for hybrid in (True, False, True):
            engine.select_mode(hybrid)
            for n in (16, 3):
                for i in range(n):
                    observe(blocked if i % 2 == 0 else scene, buffer=engine.rows[i])
                    engine.state[i] = scene["ego"]["v"], .015, 0, 0, 1
                actions = engine.replay(n)
                self.assertEqual(len(actions.choice), n)
                self.assertFalse(actions.all_zero[1::2].any())
                self.assertFalse(actions.zero_mask[1::2].any())
                if hybrid:
                    self.assertTrue(actions.all_zero[::2].all())
                    self.assertTrue((actions.choice[::2] == -1).all())
                    self.assertTrue((actions.zero_mask[::2] & 1).all())
                    self.assertTrue((actions.controls[::2, :, 1] == -4).all())
                else:
                    self.assertFalse(actions.all_zero[::2].any())
                if n == 16:
                    clear = actions.controls[1].copy()
                else:
                    np.testing.assert_array_equal(actions.controls[1], clear)
