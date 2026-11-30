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


class ContractTest(unittest.TestCase):
    def test_c2_layout(self):
        self.assertEqual(C.OBS_SIZE, 118)
        self.assertEqual((C.OBS_EGO, C.OBS_LEAD, C.OBS_VEHICLES_AT), (24, 4, 28))
        self.assertEqual(C.ACTIONS, ("keep", "change_left", "change_right", "speed_up", "speed_down", "gap_shorter", "gap_longer"))
        self.assertEqual(C.OBS_NAMES[17:24], ("speed_limit", "set_speed_ceiling", "route_side", "route_distance",
                                              "lane_end_distance", "stop_ahead", "stop_distance"))
        mask = np.ones((2, 7), dtype=bool)
        lane = C.apply_action_set(mask, "lane")
        self.assertTrue(lane[:, :3].all() and not lane[:, 3:].any())
        self.assertTrue(mask.all())  # a copy
        with self.assertRaises(ValueError):
            C.apply_action_set(mask, "speed")


class OnnxTest(unittest.TestCase):
    def test_parity_on_random_inputs(self):
        import export_onnx
        torch.manual_seed(1)
        net = M.PolicyNet()
        with tempfile.TemporaryDirectory() as d:
            path = export_onnx.export(net, f"{d}/policy.onnx")
            self.assertTrue(export_onnx.parity(net, path, sim_samples=0))

    def test_metadata_and_lane_action_set(self):
        import onnx
        import export_onnx
        torch.manual_seed(2)
        net = M.PolicyNet()
        with tempfile.TemporaryDirectory() as d:
            M.save(f"{d}/lane.pt", net, action_set="lane", kind="test")
            loaded, data = M.load(f"{d}/lane.pt")
            self.assertEqual(data["action_set"], "lane")
            path = export_onnx.export(loaded, f"{d}/policy.onnx", data["action_set"])
            meta = export_onnx.read_metadata(path)
            self.assertEqual(meta, {"contract": "ets2-tactical-policy", "contract_version": "1", "obs_size": "118",
                                    "actions": "keep,change_left,change_right,speed_up,speed_down,gap_shorter,gap_longer",
                                    "action_set": "lane", "decision_period_s": "1.0"})
            model = onnx.load(str(path))
            self.assertEqual([o.version for o in model.opset_import if o.domain in ("", "ai.onnx")], [17])
            self.assertTrue(export_onnx.parity(loaded, path, sim_samples=0, action_set="lane"))
            # The other action set's metadata does not pass the check.
            self.assertFalse(export_onnx.parity(loaded, path, sim_samples=0, action_set="all"))
            import onnxruntime as ort
            session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            obs = np.zeros((3, 118), dtype=np.float32)
            mask = C.apply_action_set(np.ones((3, 7), dtype=np.float32), "lane")
            (logits,) = session.run(["logits"], {"obs": obs, "mask": mask})
            self.assertTrue((logits[:, 3:] == C.MASKED_LOGIT).all())
            self.assertTrue((logits.argmax(1) < 3).all())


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

    def test_lane_action_set_and_idm_mobil_query(self):
        from vecenv import VecEnv
        with VecEnv(workers=2, policy="behavior_tree", scenarios=(3,), seed=2, action_set="lane", episode_s=5, ego_lane=1) as env:
            obs, mask = env.reset()
            self.assertEqual(obs.shape, (2, 118))
            self.assertFalse(mask[:, 3:].any())
            idm = env.idm_mobil_actions()
            self.assertEqual(idm.shape, (2,))
            self.assertTrue(set(idm.tolist()) <= {0, 1, 2})
            env.step([0, 0])


if __name__ == "__main__":
    unittest.main()
