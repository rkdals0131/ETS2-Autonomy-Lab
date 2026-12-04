"""The Python wrapper over the simulator DLL: reset, random masked decisions, observation length,
determinism, the behavior tree policy. Run from apps/sim/python (ctest does):
    python -m unittest -v test_ets2sim
By default the short form (enough for the ctypes binding: 50 random decisions, 10 s episodes, a
few seconds in all); ETS2_SLOW_TESTS=1 runs the original lengths (1,000 decisions, 60 s episodes).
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
    def test_random_masked_decisions(self):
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
        env = ets2sim.Ets2SimEnv(policy="behavior_tree", scenario=0, episode_s=EPISODE_S)
        env.reset(seed=2)
        truncated = False
        while not truncated:
            _, _, terminated, truncated, info = env.step(0)
            self.assertFalse(terminated)
        self.assertAlmostEqual(info["metrics"]["time_s"], EPISODE_S, places=3)
        env.close()

    def test_teacher_action_and_idm_mobil(self):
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
