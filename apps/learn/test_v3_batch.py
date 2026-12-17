"""Stage 5A의 단건 드라이버와 도시 DLL의 CUDA 배치 추론 대조.

검증 수준: 통합 시험
[배치 추론](traj/v3_batch.py) [기존 관측](traj/v3_obs.py) [단건 추론](traj/v3_driver.py)
[관측 배열](../sim/src/v3_observation.hpp) [관측 계산](../sim/src/v3_observation.cpp)
[정책 요청](../sim/src/city/vector_pool.cpp) [래퍼](../sim/python/city_vec.py) [계획 실행](../sim/python/vec_eval.py)
"""
import copy
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

import numpy as np
import torch

from mppi.planner import warm_scenes
from traj import scene, v3_batch, v3_driver
from traj.v3_obs import SHAPES, observe

ROOT = Path(__file__).resolve().parents[2]
CHECKPOINT = ROOT/"apps/learn/runs/v3-stage5/v3/r0_s5/best.pt"
sys.path.insert(0, str(ROOT/"apps/sim/python"))
from city_strips import DEFAULT_GAME  # noqa: E402
from city_vec import CityVec  # noqa: E402
from vec_eval import groups  # noqa: E402


@unittest.skipUnless(torch.cuda.is_available() and CHECKPOINT.is_file(), "CUDA와 Stage 5A 가중치가 필요합니다.")
class BatchDriver(unittest.TestCase):
    def test_city(self):
        """개발 장면과 자연 교통에서 과거 이력·지도·차량 순서 및 배치별 선택과 명령을 단건과 비교한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        runs = json.loads((ROOT/"apps/sim/scenarios/stage5_demo.json").read_text(encoding="utf8"))["runs"]
        if not (ROOT/"apps/sim/build/city_vec.dll").is_file() or not (Path(DEFAULT_GAME)/"base.scs").is_file():
            self.skipTest("도시 DLL과 게임 지도 원본이 필요합니다.")
        for run in runs:
            args = run["args"]
            for key in ("--graph", "--junctions", "--route"):
                if key in args and not (ROOT/args[args.index(key)+1]).is_file():
                    self.skipTest("개발 장면의 도로 파일이 필요합니다.")
        self.addCleanup(torch.set_num_threads, torch.get_num_threads())
        torch.set_num_threads(1)
        # 실제 계획의 궤적 추종과 이전 모델 설정을 CLI의 Stage 5A 직접 제어 옵션으로 바꾼다.
        args = SimpleNamespace(ets2_parity=True, model=str(CHECKPOINT), mode="hybrid")
        ((model, hybrid, weight, audit), selected), = groups(args, runs).items()
        runs = list(selected)
        batch = v3_batch.V3Batch(model, 16, hybrid, weight, audit)
        ref = v3_driver.V3Driver(CHECKPOINT, hybrid=True)
        ref.warm()
        # 추론은 직렬이다. 가중치와 입출력 버퍼만 공유하고 재시작할 때 이력을 각자 만든다.
        drivers = [copy.copy(ref) for _ in range(batch.size)]
        inputs = v3_batch.views(batch.rows)
        traffic = next(r for r in runs if r["case"] == "city")
        # 칼레 빈 도로 254.7초 부근의 직선. 목표까지 남은 거리의 미세한 차이가
        # 지도 입력의 FP16 반올림과 그 뒤의 정책 선택을 바꾸던 구간이다.
        approach = dict(traffic, args=[*traffic["args"], "--no-traffic", "--start",
                                       "-30886.559,-4279.495,16.2065", "--start-speed", "34.16"])
        cases = runs + [traffic]*(batch.size-len(runs)-1) + [approach]
        with CityVec(batch.size) as pool:
            for i, run in enumerate(cases):
                seed = run["seed"] if i < len(runs) else 760100+i
                pool.configure(i, [*run["args"], "--seed", seed], hybrid=hybrid)
                drivers[i].reset_episode(seed)
            for _ in range(23):
                slots = pool.step_until_policy()
                self.assertEqual(len(slots), batch.size)
                actions = batch.solve(pool)
                for row, slot in enumerate(slots):
                    s = scene.finite_scene(pool.scene(slot))
                    driver = drivers[slot]
                    answer = driver.solve(s)
                    for key, v in driver.views.items():
                        actual = inputs[key][row]
                        np.testing.assert_allclose(actual, v, rtol=0, atol=1e-4, err_msg=key)
                        # 유효 여부·종류·방향지시등은 실수 근사로 비교하지 않는다.
                        if key in ("signal_type", "prev_valid"):
                            np.testing.assert_array_equal(actual, v)
                    for key, channel in (("agent_attr", slice(2, None)), ("agents", 6), ("rig_bodies", 9),
                                         ("ego_hist", 9), ("map_attr", slice(0, 9)), ("map", 9),
                                         ("corridor", [10, 11, 12, 14])):
                        np.testing.assert_array_equal(inputs[key][row][..., channel], driver.views[key][..., channel])
                    np.testing.assert_array_equal(inputs["map"][row, ..., 10].astype(np.float16),
                                                  driver.views["map"][..., 10].astype(np.float16))
                    det = pool.details[row]
                    ids = [str(det.ids[k]) for k in actions.ids[row] if k >= 0]
                    self.assertEqual(ids, driver.last["relevant_ids"])
                    self.assertEqual(actions.choice[row], driver.last["choice"])
                    self.assertEqual(actions.lever[row], answer["lever"])
                    self.assertEqual(actions.zero_mask[row].tolist(), driver.zero_mask)
                    np.testing.assert_allclose(actions.scores[row], driver.last["scores"], atol=.002, rtol=0)
                    applied = answer["controls"]
                    np.testing.assert_allclose(actions.controls[row, :, 0], applied["steer"][:80], atol=1e-6, rtol=0)
                    np.testing.assert_allclose(actions.controls[row, :, 1], applied["accel"], atol=1e-6, rtol=0)
                actions.submit(pool)

    def test_stop_and_padding(self):
        """정지차 보호로 전 후보가 탈락하는 행과 통과하는 행을 섞고 패딩 후에도 RAW와 Hybrid를 각각 대조한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        s = warm_scenes()[0]
        s["ego"].update(v=5.3/3.6, trailer=None, steer=.015, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        with_car = dict(s, objects=[[7.30, -.2, 0., 0., 4.27, 1.78, 0., 0, 77]])
        clear = dict(s, objects=[])
        for hybrid in (True, False):
            batch = v3_batch.V3Batch(CHECKPOINT, 16, hybrid=hybrid)
            driver = v3_driver.V3Driver(CHECKPOINT, hybrid=hybrid)
            driver.warm()
            rows = v3_batch.views(batch.rows)
            for n in (16, 3):
                scenes = [with_car if i % 2 == 0 else clear for i in range(n)]
                for i, item in enumerate(scenes):
                    obs, _ = observe(item)
                    for k in SHAPES:
                        rows[k][i] = obs[k]
                    batch.state[i] = item["ego"]["v"], item["ego"]["steer"], 0, 0, 1
                actions = batch.infer(n)
                self.assertEqual(len(actions.choice), n)
                if hybrid:
                    self.assertEqual(actions.choice[0], -1)
                    self.assertTrue(actions.all_zero[0])
                    self.assertFalse(actions.all_zero[1])
                    self.assertTrue((actions.controls[0, :, 1] == -4).all())
                for i, item in enumerate(scenes):
                    driver.reset_episode(i)
                    reference = driver.solve(item)
                    self.assertEqual(actions.choice[i], driver.last["choice"])
                    self.assertEqual(actions.lever[i], reference["lever"])
                    self.assertEqual(actions.zero_mask[i].tolist(), driver.zero_mask)
                    np.testing.assert_allclose(actions.scores[i], driver.last["scores"], rtol=0, atol=.002)
                    np.testing.assert_allclose(actions.traj[i, 1::2], np.asarray(reference["traj"])[2:, 1:],
                                               rtol=0, atol=1e-5)
