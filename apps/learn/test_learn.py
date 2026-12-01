"""Quick checks of the learning pipeline. From apps/learn:
    .venv-cuda\\Scripts\\python -m unittest -v test_learn      (the GPU environment)
    .venv\\Scripts\\python -m unittest -v test_learn           (the CPU-only one: the CUDA checks skip)
Network structures and sizes, old and new checkpoints, ONNX parity per structure, the stage-A
sweep's situations, held-out split by episode, nested data subsets and resumable entries
(sweep.py), the report's device column, device choice (devices.py: auto falls back to the CPU
without CUDA or when it fails; a training that runs out of GPU memory trains again on the CPU;
GPU and CPU fits agree to rounding), and the simulator's worker processes.
"""
import json
import tempfile
import unittest
from unittest import mock

import numpy as np
import torch

import contract as C
import devices as D
import model as M

HAS_CUDA = torch.cuda.is_available()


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


def _scaled_head(net, seed=0):
    """Logits of order 1 (the initial actor output layer is tiny), so parity checks mean something."""
    g = torch.Generator().manual_seed(seed)
    with torch.no_grad():
        net.actor[-1].weight.copy_(torch.randn(net.actor[-1].weight.shape, generator=g))
    return net


class StructuresTest(unittest.TestCase):
    def test_every_structure_and_size_builds_near_its_preset(self):
        obs = torch.randn(3, C.OBS_SIZE)
        mask = torch.ones(3, C.ACTION_COUNT)
        for s in M.STRUCTURES:
            for z in M.SIZES:
                net = M.build(s, z)
                logits, value = net(obs, mask)
                self.assertEqual(tuple(logits.shape), (3, C.ACTION_COUNT))
                self.assertEqual(tuple(value.shape), (3,))
                n = M.actor_parameter_count(net)
                self.assertLess(abs(n / M.SIZE_TARGETS[z] - 1), 0.10, f"{s} {z}: {n}")
                self.assertGreater(M.parameter_count(net), n)   # a value head for PPO
                self.assertEqual(net.arch, {"structure": s, "size": z, "kwargs": M.PRESETS[s][z]})

    def test_todays_network_and_old_checkpoints(self):
        net = M.PolicyNet()
        self.assertEqual((M.parameter_count(net), M.actor_parameter_count(net)), (106_248, 56_711))
        with tempfile.TemporaryDirectory() as d:
            # A checkpoint as written before 2026-12-01: no "arch".
            torch.save({"model": net.state_dict(), "obs_size": C.OBS_SIZE, "actions": C.ACTIONS,
                        "contract_version": C.CONTRACT_VERSION, "action_set": "lane"}, f"{d}/old.pt")
            loaded, data = M.load(f"{d}/old.pt")
            self.assertIsInstance(loaded, M.PolicyNet)
            obs = torch.randn(4, C.OBS_SIZE)
            torch.testing.assert_close(loaded.logits(obs, torch.ones(4, 7)), net.logits(obs, torch.ones(4, 7)))
            # New checkpoints round-trip their structure and size.
            for s in M.STRUCTURES:
                net = M.build(s, "10k")
                M.save(f"{d}/{s}.pt", net, action_set="lane")
                loaded, data = M.load(f"{d}/{s}.pt")
                self.assertEqual(type(loaded), type(net))
                self.assertEqual(data["arch"]["structure"], s)
                torch.testing.assert_close(loaded.logits(obs, torch.ones(4, 7)), net.logits(obs, torch.ones(4, 7)))

    def test_attention_ignores_empty_slots_and_never_masks_the_ego_token(self):
        torch.manual_seed(3)
        net = _scaled_head(M.build("attn", "10k"))
        obs = torch.zeros(2, C.OBS_SIZE)
        obs[:, :C.OBS_VEHICLES_AT] = torch.randn(2, C.OBS_VEHICLES_AT)
        noisy = obs.clone()
        # Empty slots (valid 0) with garbage in their other values change nothing; with every slot
        # empty only the ego token counts (no fully masked row, no NaN).
        for k in range(M.SLOT_COUNT):
            noisy[:, C.OBS_VEHICLES_AT + 5 * k + 1:C.OBS_VEHICLES_AT + 5 * k + 5] = torch.randn(2, 4) * 3
        a, b = net.features(obs), net.features(noisy)
        self.assertTrue(bool(torch.isfinite(a).all()))
        torch.testing.assert_close(a, b)
        # A vehicle in a slot does change it.
        full = obs.clone()
        full[:, C.OBS_VEHICLES_AT:C.OBS_VEHICLES_AT + 5] = torch.tensor([1.0, 0.3, -0.2, 0.25, 0.0])
        self.assertGreater(float((net.features(full) - a).abs().max().detach()), 1e-4)

    def test_onnx_parity_for_every_structure(self):
        import export_onnx
        for s in M.STRUCTURES:
            for z in ("10k", "100k"):
                torch.manual_seed(4)
                net = _scaled_head(M.build(s, z))
                with tempfile.TemporaryDirectory() as d:
                    path = export_onnx.export(net, f"{d}/policy.onnx", "lane")
                    # Batches 1, 7 and 256 (dynamic batch), the lane action set's mask and metadata.
                    self.assertTrue(export_onnx.parity(net, path, sim_samples=0, action_set="lane"), f"{s} {z}")


def _obs(**values):
    """A hand-made observation: ego fields by name, slots as (lane, slot, centre m, speed diff m/s, length m)."""
    o = np.zeros(C.OBS_SIZE, dtype=np.float32)
    o[[20, 21, 23]] = 1.0  # no route, lane end or stop
    vehicles = values.pop("vehicles", [])
    for name, v in values.items():
        o[C.OBS_NAMES.index(name)] = v
    for lane, slot, centre, dv, length in vehicles:
        at = C.OBS_VEHICLES_AT + (lane * C.OBS_SLOTS_PER_LANE + slot) * C.OBS_SLOT
        o[at:at + 5] = [1.0, centre / 100, dv / 10, length / 20, 0.0]
    return o


class SituationsTest(unittest.TestCase):
    def test_situations_from_hand_made_observations(self):
        import sweep
        v, set_v = 22.0 / 25, 24.0 / 25
        cases = {
            "free road": _obs(speed=v, set_speed=set_v, left_lane=1),
            "slow lead": _obs(speed=v, set_speed=set_v, lead_valid=1, lead_gap=0.6, lead_relative_speed=-0.3),
            "lead slower but within the margin": _obs(speed=v, set_speed=set_v, lead_valid=1, lead_gap=0.6, lead_relative_speed=-0.05),
            "slow lead too far": _obs(speed=v, set_speed=set_v, lead_valid=1, lead_gap=1.5, lead_relative_speed=-0.5),
            "left blocked beside": _obs(speed=v, set_speed=set_v, left_lane=1, vehicles=[(1, 3, -5.0, 0.0, 4.5)]),
            "left car far behind": _obs(speed=v, set_speed=set_v, left_lane=1, vehicles=[(1, 3, -40.0, 0.0, 4.5)]),
            "signalling": _obs(speed=v, set_speed=set_v, fsm_signal=1, fsm_side=-1),
            "moving over": _obs(speed=v, set_speed=set_v, fsm_execute=1, fsm_side=1),
            "done": _obs(speed=v, set_speed=set_v, fsm_done=1),
            "lane end": _obs(speed=v, set_speed=set_v, lane_end_distance=0.4),
            "right free": _obs(speed=v, set_speed=set_v, right_lane=1, lane_index=1 / 3),
            "right slow truck ahead": _obs(speed=v, set_speed=set_v, right_lane=1, vehicles=[(2, 0, 60.0, -6.0, 13.6)]),
            "right fast car ahead": _obs(speed=v, set_speed=set_v, right_lane=1, vehicles=[(2, 0, 60.0, 4.0, 4.5)]),
            "right blocked beside": _obs(speed=v, set_speed=set_v, right_lane=1, vehicles=[(2, 3, -20.0, 0.0, 13.6)]),
        }
        sit = sweep.situations(np.stack(list(cases.values())))
        got = {name: {s for s in sweep.SITUATIONS if sit[s][k]} for k, name in enumerate(cases)}
        expect = {
            "free road": {"no_lead"}, "slow lead": {"slow_lead"}, "lead slower but within the margin": set(),
            "slow lead too far": set(), "left blocked beside": {"no_lead", "side_blocked"}, "left car far behind": {"no_lead"},
            "signalling": {"no_lead", "changing"}, "moving over": {"no_lead", "changing"}, "done": {"no_lead"},
            "lane end": {"no_lead", "lane_end"}, "right free": {"no_lead", "keep_right_possible"},
            "right slow truck ahead": {"no_lead"}, "right fast car ahead": {"no_lead", "keep_right_possible"},
            "right blocked beside": {"no_lead", "side_blocked"},
        }
        self.assertEqual(got, expect)

    def test_open_loop_metrics(self):
        import sweep
        label = np.array([0, 0, 0, 0, 1, 1, 2, 2])
        pred = np.array([0, 0, 0, 1, 1, 0, 2, 2])
        where = np.array([1, 1, 0, 0, 1, 1, 0, 0], bool)
        m = sweep.open_loop_metrics(pred, label, {"x": where, "none": np.zeros(8, bool)})
        self.assertAlmostEqual(m["accuracy"], 6 / 8)
        self.assertAlmostEqual(m["balanced_accuracy"], (3 / 4 + 1 / 2 + 1) / 3)
        self.assertAlmostEqual(m["change_left_recall"], 0.5)
        self.assertAlmostEqual(m["change_left_precision"], 0.5)
        self.assertEqual((m["sit_x_n"], m["sit_x_acc"]), (4, 0.75))
        self.assertAlmostEqual(m["sit_x_bacc"], (1 + 0.5) / 2)
        self.assertEqual(m["sit_none_n"], 0)
        self.assertTrue(np.isnan(m["sit_none_acc"]))


def _synthetic_run(root, episodes=12, length=40, seed=0):
    """A run folder as sweep.py collect leaves it, with random decisions (no simulator)."""
    import pathlib
    import sweep
    rng = np.random.default_rng(seed)
    n = episodes * length
    episode = np.repeat(np.arange(episodes), length)
    obs = rng.uniform(-1, 1, (n, C.OBS_SIZE)).astype(np.float32)
    mask = np.ones((n, C.ACTION_COUNT), bool)
    tree = rng.choice(3, n, p=[0.8, 0.1, 0.1])
    data = {"obs": obs, "mask": mask, "action": tree, "tree_action": tree, "idm_action": np.zeros(n, np.int64), "episode": episode}
    root = pathlib.Path(root)
    (root / "data").mkdir(parents=True)
    for k, v in data.items():
        np.save(root / "data" / f"{k}.npy", v)
    held = sweep.heldout_split(episode, 0.25, 7)
    sweep.write_json(root / "split.json", {"heldout_episodes": held.tolist(), "train_decisions": int((~np.isin(episode, held)).sum())})
    return data, held


class SweepDataTest(unittest.TestCase):
    def test_heldout_split_and_subsets_are_by_episode(self):
        import sweep
        episode = np.repeat(np.arange(20), 50)
        np.random.default_rng(1).shuffle(episode)        # decisions of workers interleave
        held = sweep.heldout_split(episode, 0.2, 7)
        self.assertEqual(len(held), 4)
        np.testing.assert_array_equal(held, sweep.heldout_split(episode, 0.2, 7))   # fixed
        is_held = np.isin(episode, held)
        all_idx = sweep.subset_indices(episode, held, None, 1)
        self.assertEqual(len(all_idx), int((~is_held).sum()))
        self.assertFalse(is_held[all_idx].any())
        small, large = sweep.subset_indices(episode, held, 120, 1), sweep.subset_indices(episode, held, 400, 1)
        self.assertEqual((len(small), len(large)), (120, 400))
        np.testing.assert_array_equal(small, large[:120])   # nested
        # Whole episodes but the last: 120 = 2 full episodes of 50 and 20 of a third.
        counts = sorted(np.bincount(episode[small]).tolist(), reverse=True)[:3]
        self.assertEqual(counts, [50, 50, 20])
        fit, val = sweep.split_by_episode(episode[large], 0.25, 2)
        self.assertFalse(set(episode[large][fit]) & set(episode[large][val]))
        self.assertTrue(val.any() and fit.any())
        self.assertEqual(sweep.parse_count("30k"), 30_000)
        self.assertEqual(sweep.parse_count("1m"), 1_000_000)
        self.assertIsNone(sweep.parse_count("all"))

    def test_train_and_open_loop_are_resumable(self):
        import os
        import pathlib
        import sweep
        tcfg = dict(sweep.TRAIN_DEFAULTS, max_samples=1, min_epochs=2, max_epochs=2, patience=0, batch=64)
        entry = {"structure": "mlp", "size": "10k", "data": "200"}
        with tempfile.TemporaryDirectory() as d:
            _synthetic_run(d)
            torch.set_num_threads(1)
            name, note = sweep.train_entry(d, entry, tcfg)
            out = pathlib.Path(d) / "entries" / name
            info = json.loads((out / "train.json").read_text())
            self.assertEqual((info["n_fit"] + info["n_val"], info["epochs_run"]), (200, 2))
            self.assertEqual(info["device"], "cuda" if HAS_CUDA else "cpu")   # auto
            self.assertEqual(info["torch"], torch.__version__)
            stamp = os.stat(out / "train.json").st_mtime_ns
            self.assertEqual(sweep.train_entry(d, entry, tcfg), (name, "skipped"))
            self.assertEqual(os.stat(out / "train.json").st_mtime_ns, stamp)
            name, note = sweep.open_loop_entry(d, name)
            result = json.loads((out / "open_loop.json").read_text())
            self.assertEqual(result["n"], 120)   # 3 held-out episodes of 40
            self.assertIn("sit_changing_acc", result)
            self.assertEqual(result["predict_device"], "cuda" if HAS_CUDA else "cpu")
            self.assertEqual(sweep.open_loop_entry(d, name), (name, "skipped"))

    def test_report_marks_the_training_device(self):
        import sweep
        rows = [{"entry": "mlp-10k-all", "structure": "mlp", "train_device": "cuda", "train_s": 12.3},
                {"entry": "attn-1m-all", "structure": "attn", "train_device": "cpu", "train_fallback": "OutOfMemoryError: x",
                 "train_s": 99.0},
                {"entry": "tree", "structure": "reference"}]
        lines = sweep.markdown(rows).splitlines()
        self.assertEqual({line.count("|") for line in lines}, {lines[0].count("|")})   # every row as wide as the header
        self.assertIn("| cuda 12 |", lines[2])
        self.assertIn("| cpu* 99 |", lines[3])
        self.assertIn("| tree | - | - | - |", lines[4])

    def test_fit_keeps_the_best_validation_epoch(self):
        import bc
        torch.manual_seed(5)
        rng = np.random.default_rng(5)
        obs = rng.uniform(-1, 1, (2000, C.OBS_SIZE)).astype(np.float32)
        action = (obs[:, 0] > 0.3).astype(np.int64)      # learnable
        mask = np.ones((2000, C.ACTION_COUNT), np.float32)
        net = M.build("mlp", "10k")
        result = bc.fit(net, obs[:1600], mask[:1600], action[:1600], epochs=6, batch=64, lr=3e-3,
                        val=(obs[1600:], mask[1600:], action[1600:]), patience=2, log=lambda _: None)
        losses = [h["val_loss"] for h in result["history"]]
        self.assertEqual(result["best_epoch"], int(np.argmin(losses)) + 1)
        self.assertGreater(result["history"][result["best_epoch"] - 1]["val_bacc"], 0.8)


def _learnable(n=2000, seed=5):
    rng = np.random.default_rng(seed)
    obs = rng.uniform(-1, 1, (n, C.OBS_SIZE)).astype(np.float32)
    return obs, np.ones((n, C.ACTION_COUNT), np.float32), (obs[:, 0] > 0.3).astype(np.int64)


class DeviceTest(unittest.TestCase):
    def test_auto_picks_the_cpu_without_cuda(self):
        said = []
        with mock.patch.object(torch.cuda, "is_available", return_value=False):
            self.assertEqual(D.pick("auto", log=said.append), torch.device("cpu"))
            self.assertEqual(len(said), 1)
            self.assertIn("CUDA is not available", said[0])
            with self.assertRaises(RuntimeError):   # a forced device does not change silently
                D.pick("cuda", log=said.append)
        self.assertEqual(D.pick("cpu", log=said.append), torch.device("cpu"))
        with self.assertRaises(ValueError):
            D.pick("gpu")

    def test_auto_picks_the_cpu_when_cuda_fails(self):
        said = []
        with mock.patch.object(torch.cuda, "is_available", return_value=True), \
                mock.patch.object(torch, "ones", side_effect=RuntimeError("CUDA error: all CUDA-capable devices are busy")):
            self.assertEqual(D.pick("auto", log=said.append), torch.device("cpu"))
        self.assertIn("CUDA failed", said[0])

    def test_cuda_errors(self):
        self.assertTrue(D.is_cuda_error(torch.OutOfMemoryError("CUDA out of memory")))
        self.assertTrue(D.is_cuda_error(RuntimeError("CUDA error: an illegal memory access was encountered")))
        self.assertTrue(D.is_cuda_error(RuntimeError("CUBLAS_STATUS_ALLOC_FAILED when calling cublasCreate")))
        self.assertFalse(D.is_cuda_error(RuntimeError("mat1 and mat2 shapes cannot be multiplied")))
        self.assertFalse(D.is_cuda_error(ValueError("CUDA")))

    def test_fit_trains_again_on_the_cpu_after_a_cuda_error(self):
        """Out of GPU memory part way (simulated, so it runs without a GPU): the fit starts again
        from the same initial weights and random state on the CPU, as if it had run there."""
        import bc
        obs, mask, action = _learnable()
        args = dict(epochs=3, batch=64, lr=3e-3, val=(obs[1600:], mask[1600:], action[1600:]), log=lambda _: None)
        real = bc._fit

        def gpu_runs_out(net, *rest):
            if rest[-1].type == "cuda":
                raise torch.OutOfMemoryError("CUDA out of memory. Tried to allocate 20.00 MiB (test)")
            return real(net, *rest)

        torch.manual_seed(7)
        plain = M.build("mlp", "10k")
        expect = bc.fit(plain, obs[:1600], mask[:1600], action[:1600], device="cpu", **args)
        torch.manual_seed(7)
        net = M.build("mlp", "10k")
        with mock.patch.object(bc, "_fit", side_effect=gpu_runs_out):
            result = bc.fit(net, obs[:1600], mask[:1600], action[:1600], device="cuda", cpu_fallback=True, **args)
            self.assertEqual(result["device"], "cpu")
            self.assertIn("OutOfMemoryError", result["fallback"])
            self.assertEqual([h["loss"] for h in result["history"]], [h["loss"] for h in expect["history"]])
            for (k, a), b in zip(net.state_dict().items(), plain.state_dict().values()):
                torch.testing.assert_close(a, b, rtol=0, atol=0, msg=k)
            with self.assertRaises(torch.OutOfMemoryError):   # without the fallback the error stands
                bc.fit(M.build("mlp", "10k"), obs[:1600], mask[:1600], action[:1600], device="cuda", **args)

    @unittest.skipUnless(HAS_CUDA, "no CUDA")
    def test_real_out_of_gpu_memory_trains_on_the_cpu(self):
        import bc
        obs, mask, action = _learnable()
        said = []
        torch.cuda.empty_cache()   # no free cached blocks to reuse
        torch.cuda.set_per_process_memory_fraction(1e-6)   # a few KiB: the first copy to the GPU fails
        try:
            result = bc.fit(M.build("mlp", "10k"), obs, mask, action, epochs=1, batch=64, device="cuda", cpu_fallback=True,
                            log=said.append)
        finally:
            torch.cuda.set_per_process_memory_fraction(1.0)
            torch.cuda.empty_cache()
        self.assertEqual(result["device"], "cpu")
        self.assertIn("OutOfMemoryError", result["fallback"])
        self.assertTrue(any("training again from the start on the CPU" in s for s in said))

    @unittest.skipUnless(HAS_CUDA, "no CUDA")
    def test_gpu_and_cpu_fits_agree_to_rounding(self):
        import bc
        obs, mask, action = _learnable()
        results, nets = {}, {}
        for dev in ("cpu", "cuda"):
            torch.manual_seed(8)
            nets[dev] = M.build("attn", "10k")
            results[dev] = bc.fit(nets[dev], obs[:1600], mask[:1600], action[:1600], epochs=2, batch=64, lr=1e-3,
                                  val=(obs[1600:], mask[1600:], action[1600:]), log=lambda _: None, device=dev)
        self.assertEqual(results["cuda"]["device"], "cuda")
        self.assertEqual(D.of(nets["cuda"]).type, "cuda")
        for a, b in zip(results["cpu"]["history"], results["cuda"]["history"]):
            self.assertAlmostEqual(a["loss"], b["loss"], delta=1e-4)
            self.assertAlmostEqual(a["val_loss"], b["val_loss"], delta=1e-4)
        # Predictions on the network's device; checkpoints and the ONNX export from a GPU network.
        import copy
        gpu_copy = copy.deepcopy(nets["cpu"]).to("cuda")
        np.testing.assert_array_equal(bc.predict(gpu_copy, obs[1600:], mask[1600:]), bc.predict(nets["cpu"], obs[1600:], mask[1600:]))
        import export_onnx
        with tempfile.TemporaryDirectory() as d:
            M.save(f"{d}/gpu.pt", nets["cuda"], action_set="lane")
            loaded, _ = M.load(f"{d}/gpu.pt")
            self.assertEqual(D.of(loaded).type, "cpu")
            for k, v in nets["cuda"].state_dict().items():
                torch.testing.assert_close(loaded.state_dict()[k], v.cpu(), rtol=0, atol=0)
            path = export_onnx.export(_scaled_head(nets["cuda"]), f"{d}/policy.onnx", "lane")
            self.assertTrue(export_onnx.parity(nets["cuda"], path, sim_samples=0, action_set="lane"))
            self.assertEqual(D.of(nets["cuda"]).type, "cuda")   # the export copies, it does not move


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
