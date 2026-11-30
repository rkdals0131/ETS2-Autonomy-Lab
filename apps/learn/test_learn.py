"""Quick checks of the learning pipeline. From apps/learn:
    .venv\\Scripts\\python -m unittest -v test_learn
"""
import tempfile
import unittest

import numpy as np
import torch

import contract as C
import model as M


class NetworkTest(unittest.TestCase):
    def test_shapes_and_size(self):
        net = M.PolicyNet()
        obs = torch.randn(5, C.OBS_SIZE)
        mask = torch.ones(5, C.ACTION_COUNT)
        logits, value = net(obs, mask)
        self.assertEqual(tuple(logits.shape), (5, C.ACTION_COUNT))
        self.assertEqual(tuple(value.shape), (5,))
        self.assertEqual(tuple(net.logits(obs, mask).shape), (5, C.ACTION_COUNT))
        self.assertLess(M.parameter_count(net), 1_000_000)

    def test_slot_order_within_a_lane_does_not_matter(self):
        net = M.PolicyNet()
        obs = torch.randn(1, C.OBS_SIZE)
        slots = obs[:, C.OBS_VEHICLES_AT:].reshape(1, C.OBS_LANES, C.OBS_SLOTS_PER_LANE, C.OBS_SLOT)
        slots[..., 0] = 1.0  # a view: obs now has every slot valid
        other = obs.clone()
        other[:, C.OBS_VEHICLES_AT:] = slots[:, :, torch.tensor([5, 4, 3, 2, 1, 0])].reshape(1, -1)
        torch.testing.assert_close(net.features(obs), net.features(other))

    def test_empty_slots_are_ignored(self):
        net = M.PolicyNet()
        obs = torch.zeros(1, C.OBS_SIZE)
        noisy = obs.clone()
        # An empty slot (valid 0) with garbage in its other values changes nothing.
        noisy[0, C.OBS_VEHICLES_AT + 1:C.OBS_VEHICLES_AT + 5] = torch.tensor([3.0, -2.0, 1.0, 1.0])
        torch.testing.assert_close(net.features(obs), net.features(noisy))

    def test_masking_never_samples_a_masked_action(self):
        torch.manual_seed(0)
        net = M.PolicyNet()
        # Large logits towards the masked actions, to make a leak visible.
        with torch.no_grad():
            net.actor[-1].bias.copy_(torch.tensor([-20.0, 20, 20, 20, 20, 20, 20]))
        n = 4000
        obs = torch.randn(n, C.OBS_SIZE)
        mask = (torch.rand(n, C.ACTION_COUNT) < 0.4).float()
        mask[:, C.KEEP] = 1
        logits, _ = net(obs, mask)
        dist = torch.distributions.Categorical(logits=logits)
        for _ in range(5):
            a = dist.sample()
            self.assertTrue(bool((mask.gather(1, a[:, None]) > 0.5).all()))
        self.assertTrue(bool((dist.probs[mask < 0.5] == 0).all()))
        self.assertTrue(bool((mask.gather(1, logits.argmax(1)[:, None]) > 0.5).all()))
        # Keep alone allowed: always keep.
        only_keep = torch.zeros(n, C.ACTION_COUNT)
        only_keep[:, C.KEEP] = 1
        logits, _ = net(obs, only_keep)
        self.assertTrue(bool((torch.distributions.Categorical(logits=logits).sample() == C.KEEP).all()))


class OnnxTest(unittest.TestCase):
    def test_parity_on_random_inputs(self):
        import export_onnx
        torch.manual_seed(1)
        net = M.PolicyNet()
        with tempfile.TemporaryDirectory() as d:
            path = export_onnx.export(net, f"{d}/policy.onnx")
            self.assertTrue(export_onnx.parity(net, path, sim_samples=0))


class VecEnvTest(unittest.TestCase):
    def test_two_workers_step_and_reset(self):
        from vecenv import VecEnv
        with VecEnv(workers=2, scenarios=(3, 0), seed=5, episode_s=3) as env:
            obs, mask = env.reset()
            self.assertEqual(obs.shape, (2, C.OBS_SIZE))
            self.assertEqual(obs.dtype, np.float32)
            self.assertEqual(mask.shape, (2, C.ACTION_COUNT))
            self.assertTrue(mask[:, C.KEEP].all())
            episodes = []
            for k in range(7):
                obs, mask, reward, term, trunc, infos = env.step([3, 0])  # speed_up, keep
                self.assertEqual(reward.shape, (2,))
                self.assertTrue(all("teacher_action" in i for i in infos))
                self.assertEqual(infos[0]["teacher_action"], 3)
                episodes += [i["episode"] for i in infos if "episode" in i]
                if k == 2:
                    self.assertTrue(trunc.all())
                    self.assertTrue(all("final_obs" in i for i in infos))
            self.assertEqual(len(episodes), 4)  # 3-decision episodes, auto reset
            self.assertEqual(len({(e["seed"]) for e in episodes}), 4)
            self.assertTrue(all(e["length"] == 3 for e in episodes))


if __name__ == "__main__":
    unittest.main()
