"""The Python wrapper over the simulator DLL: reset, random masked decisions, observation length,
determinism, the behavior tree policy. Run from apps/sim/python (ctest does):
    python -m unittest -v test_ets2sim
By default the short form (enough for the ctypes binding: 50 random decisions, 10 s episodes, a
few seconds in all); ETS2_SLOW_TESTS=1 runs the original lengths (1,000 decisions, 60 s episodes).

검증 수준: 통합 시험  [ets2sim](ets2sim.py)
"""
import os
import time
import unittest

import numpy as np

import ets2sim

SLOW = os.environ.get("ETS2_SLOW_TESTS") == "1"
DECISIONS = 1000 if SLOW else 50
EPISODE_S = 60 if SLOW else 10
TRACE = 30 if SLOW else 10


class WrapperTest(unittest.TestCase):
    def test_measured_adjacent_lead_is_not_a_current_lane_leader(self):
        """옆 차로 앞차를 현재 차로의 ACC 대상으로 선택하지 않음"""
        env = ets2sim.Ets2SimEnv(scenario=3, curves=0, lanes=2, ego_lane=1,
                                 lead_side=1, lead_gap_m=25, lead_speed_mps=15, lead_length_m=5)
        self.addCleanup(env.close)
        obs, _ = env.reset(21)
        self.assertFalse(obs[24])  # ACC's current lane
        self.assertTrue(obs[88])   # Nearest car in the right lane
        self.assertAlmostEqual(obs[0]*25. + obs[90]*10., 15., places=4)

    def test_recorded_follower_starts_at_the_trailer_and_reacts_to_braking(self):
        """후속 차량의 초기 거리를 트레일러 기준으로 설정하고 제동 반응 확인"""
        env = ets2sim.Ets2SimEnv(scenario=3, lanes=1, curves=0, ego_speed_kmh=72)
        self.addCleanup(env.close)
        rear = .478 + 13.6 - 1.2  # bumper behind the C2 pose
        state = dict(follower_gap_m=15., follower_speed_mps=22., follower_length_m=4.6)
        obs, _ = env.reset(10, state)
        self.assertAlmostEqual(-obs[44]*100 - obs[46]*10 - rear, 15., places=4)
        self.assertAlmostEqual(obs[0]*25 + obs[45]*10, 22., places=4)
        coast, *_ = env.step(0)
        env.reset(10, state)
        brake, *_ = env.step(0, accel_cap_mps2=-2.)
        self.assertLess(brake[0]*25 + brake[45]*10, coast[0]*25 + coast[45]*10)
        empty, _ = env.reset(10, dict(follower_gap_m=-1))
        self.assertFalse(empty[43])

    def test_preparation_acceleration_distinguishes_brakes_and_releases_on_merge(self):
        """합류 전 감속과 가속에 따라 뒤차 반응 구분"""
        env = ets2sim.Ets2SimEnv(scenario=3, curves=0, action_set="lane")
        self.addCleanup(env.close)

        def speeds(limit):
            env.reset(11)
            for _ in range(3):
                obs, *_ = env.step(1, accel_cap_mps2=limit)
            return obs[0]
        self.assertLess(speeds(-2.), speeds(-.75))

        def while_merging(limit):
            env.reset(11)
            for _ in range(4):
                _, _, _, _, info = env.step(1)
            self.assertEqual(info["metrics"]["lane_changes_started"], 1)
            obs, *_ = env.step(1, accel_cap_mps2=limit)
            return obs[0]
        self.assertEqual(while_merging(None), while_merging(-2.))

    def test_measured_lead_speed_is_hidden_until_motion_and_scoped_to_one_reset(self):
        """정지 상태의 앞차 속도를 숨기고 재설정 후 이전 속도를 사용하지 않음"""
        env = ets2sim.Ets2SimEnv(scenario=3, traffic=0, lanes=1, curves=0, ego_speed_kmh=20,
                                 lead_gap_m=50, lead_speed_mps=10, lead_length_m=4.5)
        self.addCleanup(env.close)
        start, initial = env.reset(7)
        for options, expected in (({"lead_trace_mps": [9., 8.]}, 8.),
                                  ({"lead_trace_mps": [10.5, 11.]}, 11.), ({}, 10.)):
            obs, info = env.reset(7, options)
            np.testing.assert_array_equal(obs, start)
            np.testing.assert_array_equal(info["action_mask"], initial["action_mask"])
            obs, *_ = env.step(0)
            # C2 gives ego speed and the nearest leader's relative speed.
            self.assertAlmostEqual(obs[0] * 25 + obs[30] * 10, expected, places=4)

    def test_cruise_cap_while_signalling_expires_at_the_next_decision(self):
        """방향지시 중 속도 상한은 다음 판단 시점에 해제"""
        env = ets2sim.Ets2SimEnv(scenario=3, curves=0, action_set="lane")
        self.addCleanup(env.close)

        def speeds(caps):
            start, _ = env.reset(11)
            result = []
            for cap in caps:
                obs, *_ = env.step(1, cruise_cap_mps=cap)
                self.assertTrue(obs[10])  # Still signalling for the left lane.
                self.assertEqual(obs[1], start[1])  # No change to the driver's set speed.
                result.append(obs[0])
            return result

        restricted = speeds((17., None))
        self.assertLess(restricted[0], speeds((None, None))[0])
        self.assertGreater(restricted[1], speeds((17., 17.))[1])

    def test_random_masked_decisions(self):
        """허용 행동을 무작위로 선택해 관측과 보상의 유한성 확인"""
        env = ets2sim.Ets2SimEnv(scenario=0)
        rng = np.random.default_rng(5)
        obs, info = env.reset(seed=11)
        self.assertEqual(obs.shape, (ets2sim.OBS_SIZE,))
        self.assertEqual(obs.dtype, np.float32)
        episodes, total, start = 1, 0.0, time.perf_counter()
        for _ in range(DECISIONS):
            mask = info["action_mask"]
            self.assertTrue(mask[0])  # keep is always allowed
            action = int(rng.choice(np.flatnonzero(mask)))
            obs, reward, terminated, truncated, info = env.step(action)
            self.assertEqual(obs.shape, (ets2sim.OBS_SIZE,))
            self.assertTrue(np.all(np.isfinite(obs)))
            self.assertTrue(np.isfinite(reward))
            total += reward
            if terminated or truncated:
                obs, info = env.reset()
                episodes += 1
        wall = time.perf_counter() - start
        m = env.metrics()
        print(f"\n{DECISIONS} decisions in {wall:.1f} s ({DECISIONS / wall:.0f}/s), {episodes} episode(s), reward {total:.1f}, "
              f"lane changes {m['lane_changes_started']:.0f}, collisions {m['collisions']:.0f}")
        env.close()

    def test_same_seed_same_observations(self):
        """같은 시드에서 관측 순서 재현"""
        runs = []
        for _ in range(2):
            env = ets2sim.Ets2SimEnv(scenario=4)
            obs, info = env.reset(seed=3)
            trace = [obs]
            for k in range(TRACE):
                obs, *_ = env.step([1, 0, 3, 0, 5, 0][k % 6])
                trace.append(obs)
            runs.append(np.stack(trace))
            env.close()
        np.testing.assert_array_equal(runs[0], runs[1])

    def test_overrides_and_errors(self):
        """설정 덮어쓰기와 잘못된 입력의 오류 전달"""
        env = ets2sim.Ets2SimEnv(scenario=3, lanes=2, episode_s=5)
        obs, info = env.reset(seed=1)
        self.assertAlmostEqual(float(obs[4]), 2 / 4)  # lane count / 4
        done = False
        for _ in range(5):
            *_, terminated, truncated, info = env.step(0)
            done = terminated or truncated
        self.assertTrue(done)
        with self.assertRaises(ets2sim.SimError):
            env.set("no_such_field", 1)
        env.close()

    def test_contract_c2_sizes_and_lane_action_set(self):
        """관측 벡터 차원과 차로 행동 집합의 경계 검사"""
        self.assertEqual(ets2sim.OBS_SIZE, 118)
        env = ets2sim.Ets2SimEnv(scenario=0, action_set="lane")
        obs, info = env.reset(seed=4)
        self.assertEqual(obs.shape, (118,))
        for _ in range(20):
            mask = info["action_mask"]
            self.assertTrue(mask[0])
            self.assertFalse(mask[3:].any())  # speed and time gap actions never allowed
            obs, _, _, _, info = env.step(0)
        self.assertGreater(info["metrics"]["speed_limit_mps"], 0)
        self.assertAlmostEqual(float(obs[17]), info["metrics"]["speed_limit_mps"] / 25, places=5)
        self.assertAlmostEqual(float(obs[18]), info["metrics"]["set_speed_ceiling_mps"] / 25, places=5)
        env.close()
        with self.assertRaises(ValueError):
            ets2sim.Ets2SimEnv(action_set="speed")

    def test_behavior_tree_policy(self):
        """행동 트리 제어의 종료 조건과 주행 지표 확인"""
        env = ets2sim.Ets2SimEnv(policy="behavior_tree", scenario=0, episode_s=EPISODE_S)
        env.reset(seed=2)
        truncated = False
        while not truncated:
            _, _, terminated, truncated, info = env.step(0)
            self.assertFalse(terminated)
        self.assertAlmostEqual(info["metrics"]["time_s"], EPISODE_S, places=3)
        env.close()

    def test_teacher_action_and_idm_mobil(self):
        """교사 행동과 교통 모델의 행동 선택 구분"""
        env = ets2sim.Ets2SimEnv(policy="behavior_tree", scenario=0, episode_s=EPISODE_S)
        _, info = env.reset(seed=2)
        self.assertEqual(info["teacher_action"], 0)
        labels = set()
        for _ in range(EPISODE_S):
            *_, info = env.step(0)
            labels.add(info["teacher_action"])
        self.assertTrue(labels <= {0, 1, 2})
        self.assertIn("out_of_right_s", info["metrics"])
        env.close()
        env = ets2sim.Ets2SimEnv(policy="idm_mobil", scenario=3, lanes=3, ego_lane=1, episode_s=30)
        env.reset(seed=1)
        applied = []
        for _ in range(30):
            expected = env.idm_mobil_action()
            *_, info = env.step(5)  # ignored
            applied.append(info["teacher_action"])
            self.assertEqual(info["teacher_action"], expected)
        self.assertIn(2, applied)  # it moves right on the empty road
        self.assertEqual(info["metrics"]["lane_index"], 0)
        env.close()


if __name__ == "__main__":
    unittest.main()
