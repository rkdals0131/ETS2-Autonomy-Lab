"""Tests for HybridBevWorldPlanner shapes, masked losses, distillation, and cache integration."""
import pathlib
import unittest
import unittest.mock

import numpy as np
import torch

from bev import cache
from bev import grid as G
from bev.world_model import CrossAttnLayer, HybridBevWorldPlanner, distillation_loss, trajectory_loss, world_model_loss


class WorldModelTest(unittest.TestCase):
    def test_forward_shapes_and_losses_on_cached_or_synthetic_grid(self):
        torch.manual_seed(0)
        sample_dir = pathlib.Path(__file__).resolve().parents[1] / "runs/bev/game/20261201-023026-702b3e07"
        if (sample_dir / "bev_cache/cache.json").exists():
            rdr = cache.Reader(sample_dir)
            try:
                x0, t0, k0 = rdr[0]
                x1, t1, k1 = rdr[1]
            finally:
                rdr.file.close()
            grid = torch.from_numpy(np.stack([x0, x1]))
            target = torch.from_numpy(np.stack([t0, t1]))
            known = torch.from_numpy(np.stack([k0, k1]))
        else:
            grid = torch.zeros((2, len(G.CHANNELS), G.ROWS, G.COLS))
            target = torch.zeros((2, G.FUTURE_STEPS, 4, G.ROWS, G.COLS))
            known = torch.ones((2, G.FUTURE_STEPS, G.ROWS, G.COLS))

        model = HybridBevWorldPlanner(d_model=64, modes=6, horizon=12, c_lidar=12, ego_dim=16, agent_dim=14)
        ego = torch.randn(2, 16)
        agents = torch.randn(2, 5, 14)
        mask = torch.tensor([[True, True, True, False, False], [True, False, False, False, False]])

        out_a = model(grid, ego, agents, mask, encoder="a", decode_world=True)
        self.assertEqual(tuple(out_a["latent"].shape), (2, 64, 40, 20))
        self.assertEqual(tuple(out_a["occ_logits"].shape), (2, 12, 2, 320, 160))
        self.assertEqual(tuple(out_a["vel"].shape), (2, 12, 2, 320, 160))
        self.assertEqual(tuple(out_a["trajs"].shape), (2, 6, 12, 4))
        self.assertEqual(tuple(out_a["mode_logits"].shape), (2, 6))

        lidar = torch.randn(2, 12, 320, 160)
        out_b = model(lidar, ego, agents, mask, encoder="b", decode_world=False)
        self.assertEqual(tuple(out_b["latent"].shape), (2, 64, 40, 20))
        self.assertNotIn("occ_logits", out_b)

        l_wm = world_model_loss(out_a["occ_logits"], out_a["vel"], target, known)
        l_dist = distillation_loss(out_b["latent"], out_a["latent"])
        l_traj = trajectory_loss(out_a["trajs"], out_a["mode_logits"], torch.randn(2, 12, 4))
        total = l_wm + l_dist + l_traj
        self.assertTrue(torch.isfinite(total).item())
        total.backward()

    def test_attention_matches_the_explicit_softmax_the_onnx_export_gets(self):
        torch.manual_seed(1)
        layer = CrossAttnLayer(64, heads=4).eval()
        q, kv = torch.randn(3, 6, 64), torch.randn(3, 50, 64)
        mask = torch.rand(3, 50) > 0.4
        mask[:, 0] = True
        with torch.no_grad():
            fast = [layer(q, kv, mask), layer(kv, kv)]
            with unittest.mock.patch("torch.onnx.is_in_onnx_export", return_value=True):
                explicit = [layer(q, kv, mask), layer(kv, kv)]
        for a, b in zip(fast, explicit):
            self.assertLess(float((a - b).abs().max()), 1e-5)


if __name__ == "__main__":
    unittest.main()
