"""Checks of the stage B trajectory pipeline (traj/). From apps/learn:
    .venv-cuda\\Scripts\\python -m unittest -v test_traj      (the GPU environment)
    .venv\\Scripts\\python -m unittest -v test_traj           (the CPU-only one)
Reading C7 samples (docs/42): real v1 lines and hand-made v2 fixtures (traj/fixtures), masks of
the fields v1 lacks, resampling of the future and of the object past, the cache (duplicate files
and lines, groups, a split by group), the network (sizes, padding that does not change the
output, the winner-takes-all loss), the baselines, the metrics (lateral and longitudinal errors,
stop compliance), and one training step, evaluation, report and ONNX round trip on the fixtures.
"""
import json
import math
import pathlib
import shutil
import tempfile
import time
import unittest

import numpy as np
import torch

from traj import metrics as MX
from traj import nets as N
from traj import scene as S
from traj import train as T

HERE = pathlib.Path(__file__).resolve().parent
FIX = HERE / "traj" / "fixtures"


def lines(path):
    return [json.loads(x) for x in pathlib.Path(path).read_text(encoding="utf-8").splitlines() if x.strip()]


class ReadTest(unittest.TestCase):
    def test_v1_line_masks_what_v1_lacks(self):
        d = lines(FIX / "v1" / "de-city-2500-s1" / "samples.jsonl")[1]
        g = S.Grid()
        s = S.tensorize(d, g)
        self.assertEqual(int(s["version"]), 1)
        self.assertEqual(len(d["route"]), 71)
        # 71 route points: 8 chunks of 10 sharing their ends, the last one of 8 points.
        self.assertEqual(s["map_mask"][:g.route_chunks].sum(1).tolist(), [10] * 7 + [8])
        self.assertEqual(s["map_mask"][g.route_chunks:].sum(), 0)                  # no lanes in v1
        np.testing.assert_allclose(s["map_pts"][1, 0, :2] * S.POS, d["route"][9], atol=1e-4)   # chunks share points
        n = len(d["objects"])
        self.assertEqual(s["obj_mask"][:, 0].sum(), min(n, g.objects))
        self.assertEqual(s["obj_mask"][:, 1:].sum(), 0)                            # no object past in v1
        self.assertEqual(s["obj_attr"][:, 3:].sum(), 0)                            # a, kind, past unknown
        for k in ("junction_mask", "conflict_mask", "goal_mask"):
            self.assertEqual(float(np.sum(s[k])), 0.0, k)
        self.assertEqual(s["ego"][20], 0)                                          # the v2 flag
        self.assertEqual(s["ego"][2], 0)
        self.assertEqual(s["ego"][11:16].sum(), 0)                                 # no lane change state
        # The 0.5 s future on the 0.5 s grid is the future itself.
        fut = np.array(d["future"])
        np.testing.assert_allclose(s["target"][:, :2], fut[:, 1:3], atol=1e-4)
        np.testing.assert_allclose(s["target"][:, 3], fut[:, 4], atol=1e-4)
        self.assertEqual(s["target_mask"].sum(), 16)
        self.assertTrue(s["situation"][S.SITUATIONS.index("following")])

    def test_v2_fixture_fields(self):
        a, c = lines(FIX / "v2" / "junction-a" / "samples.jsonl")
        meta = S.read_meta(FIX / "v2" / "junction-a")
        self.assertTrue(meta["found"])
        self.assertEqual((meta["future_step_s"], meta["past_step_s"]), (0.1, 0.5))
        g = S.Grid()
        s = S.tensorize(a, g, meta)
        self.assertEqual(int(s["version"]), 2)
        lanes = s["map_attr"][g.route_chunks:]
        used = s["map_mask"][g.route_chunks:].sum(1) > 0
        # The ego's lane first, then the junction lane on the route, the left lane, the crossing road.
        rel = [int(np.argmax(x[2:6])) for x in lanes[used]]
        self.assertEqual(rel[0], 0)
        self.assertTrue(lanes[used][0][6])                                         # on the route
        self.assertIn(1, rel)                                                      # rel -1
        self.assertEqual(int(used.sum()), 3 + 2 + 3 + 5)                           # 26, 12, 26 and 41 points in chunks of 10
        # Objects by distance: 10.0 (parked, no past), -15 (two past), 25 (two past), 45 (one past).
        o = s["obj_mask"]
        self.assertEqual(o[:4].sum(1).tolist(), [1, 3, 3, 2])
        self.assertEqual(int(np.argmax(s["obj_attr"][0, 4:10])), 3)                # parked car
        self.assertEqual(int(np.argmax(s["obj_attr"][3, 4:10])), 2)                # trailer
        self.assertAlmostEqual(float(s["obj_attr"][2, 2] * S.ACC), 0.3, places=5)  # a
        # Object 11's past at -0.5 and -1.0 s, x/POS.
        np.testing.assert_allclose(s["obj_pts"][2, 1:, 0] * S.POS, [21.8, 18.6], atol=1e-4)
        np.testing.assert_allclose(s["obj_pts"][2, 1:, 5], [-0.5, -1.0])
        self.assertEqual(s["junction_mask"].sum(), 1)
        self.assertEqual(s["junction"][0, 2], 1)                                   # left
        self.assertEqual(s["conflict_mask"].sum(), 2)
        self.assertEqual(s["conflict"][0, 5], 1)                                   # theirs (12) over ours (10)
        self.assertEqual(s["stop"][1], 1)
        self.assertAlmostEqual(float(s["stop"][6] * S.DIST), 21.8, places=4)
        self.assertEqual(float(s["goal_mask"]), 1)
        self.assertEqual(s["light_mask"].sum(), 1)
        self.assertEqual(int(np.argmax(s["light"][0, 3:])), S.LIGHT_STATES.index(2))   # red
        e = s["ego"]
        self.assertEqual((e[8], e[12], e[16], e[20]), (1, 0, 1, 1))                # lever -1, lane change none, trailer, v2
        self.assertEqual(e[11], 1)
        # Future every 0.1 s resampled to 0.5 s: the braking profile at 1 s, stopped at the line.
        a_brake = 64 / (2 * 21.8)
        self.assertAlmostEqual(float(s["target"][1, 0]), 8 - 0.5 * a_brake, places=2)
        self.assertAlmostEqual(float(s["target"][-1, 0]), 21.8, places=2)
        self.assertTrue(s["situation"][S.SITUATIONS.index("light_stop")])
        self.assertTrue(s["situation"][S.SITUATIONS.index("junction_turn")])
        self.assertFalse(s["situation"][S.SITUATIONS.index("following")])          # the car at 25 m is in the left lane
        # The yield line: a field C7 does not know is ignored; the teacher label counts.
        sc = S.tensorize(c, g, meta)
        self.assertTrue(sc["situation"][S.SITUATIONS.index("yield_wait")])
        self.assertEqual(int(sc["teacher_yield"]), 1)
        self.assertEqual(float(sc["goal_mask"]), 0)
        self.assertEqual(sc["ego"][16], 0)                                         # no trailer
        (b,) = lines(FIX / "v2" / "straight-b" / "samples.jsonl")
        sb = S.tensorize(b, g, S.read_meta(FIX / "v2" / "straight-b"))
        self.assertTrue(sb["situation"][S.SITUATIONS.index("lane_change")])
        self.assertTrue(sb["situation"][S.SITUATIONS.index("following")])
        self.assertEqual(int(sb["teacher_side"]), -1)
        self.assertEqual(sb["ego"][14], 1)                                         # execute
        self.assertEqual(sb["ego"][15], -1)

    def test_resampling(self):
        # 0.1 s output from 0.5 s points: linear between them (and from the state now).
        fut = [[0.5, 1.0, 0.0, 0.0, 2.0], [1.0, 2.0, 0.0, 0.0, 2.0]]
        out, mask = S.resample_future(fut, 2.0, 0.1 * np.arange(1, 16))
        np.testing.assert_allclose(out[:10, 0], 0.2 * np.arange(1, 11), atol=1e-6)
        self.assertEqual(mask.tolist(), [1] * 10 + [0] * 5)                         # never extrapolated
        # Yaw across +-pi: interpolated the short way.
        out, _ = S.resample_future([[1.0, 0, 0, 3.1, 1], [2.0, 0, 0, -3.1, 1]], 1.0, np.array([1.5]))
        self.assertAlmostEqual(abs(float(out[0, 2])), math.pi, places=3)
        # Past: none older than the oldest point.
        past, pm = S.resample_past([[-0.6, 0.0, 0.0, 0.0, 1.0]], (1.0, 0.0, 0.0, 1.0), S.Grid())
        self.assertEqual(pm.tolist(), [1, 0])
        self.assertAlmostEqual(float(past[0, 1]), 1.0 - 0.5 / 0.6, places=6)

    def test_route_projection(self):
        route = np.array([[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]])
        s, lat, head = S.route_project(np.array([[5.0, 1.0], [11.0, 5.0], [10.0, 15.0], [-3.0, 0.0]]), route)
        np.testing.assert_allclose(s, [5.0, 15.0, 25.0, -3.0])
        np.testing.assert_allclose(lat, [1.0, -1.0, 0.0, 0.0])
        np.testing.assert_allclose(head, [0.0, math.pi / 2, math.pi / 2, 0.0])


class CacheTest(unittest.TestCase):
    def test_duplicates_groups_and_split(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            tmp = pathlib.Path(tmp)
            src = tmp / "src"
            shutil.copytree(FIX, src)
            # The same episode copied elsewhere, and an episode that starts like another one.
            shutil.copytree(src / "v1" / "de-city-2500-s1", src / "again" / "de-city-2500-s1")
            first = (src / "v1" / "de-start-s2" / "samples.jsonl").read_text(encoding="utf-8").splitlines()[0]
            (src / "again" / "rb-new-s2").mkdir(parents=True)
            extra = lines(src / "v1" / "de-city-2500-s1" / "samples.jsonl")[0]
            extra["t"] = 99.0
            (src / "again" / "rb-new-s2" / "samples.jsonl").write_text(first + "\n" + json.dumps(extra) + "\n", encoding="utf-8")
            info = S.build_cache([src], tmp / "cache", log=lambda *_: None)
            self.assertEqual(info["files"], 6)
            self.assertEqual(info["duplicate_files"], 1)
            self.assertEqual(info["duplicate_lines"], 1)
            self.assertEqual(info["samples"], 5 + 3 + 1)
            self.assertEqual(info["versions"], {"1": 6, "2": 3})
            groups = {pathlib.Path(e["path"]).parent.name: e["group"] for e in info["episode_list"]}
            self.assertEqual(groups["de-city-2500-s1"], "de|seed 1")
            self.assertEqual(groups["rb-new-s2"], "rb|seed 2")
            self.assertEqual(groups["junction-a"], "fixture-junction|seed 7")
            arrays, info2 = S.load_cache(tmp / "cache", mmap=False)
            self.assertEqual(arrays["map_pts"].shape[1:], (56, 10, 4))
            self.assertEqual(len(arrays["episode"]), 9)
            split = S.split_groups(info2, 0.2, 0.2, seed=3)
            self.assertEqual(split["unit"], "group")
            parts = {}
            for part in ("train", "val", "test"):
                for e in split[part]:
                    parts.setdefault(info2["episode_list"][e]["group"], set()).add(part)
            self.assertTrue(all(len(p) == 1 for p in parts.values()))                 # a group never straddles
            self.assertEqual(sorted(sum((split[p] for p in ("train", "val", "test")), [])), list(range(5)))


def batch_of(samples):
    return [torch.from_numpy(np.stack([s[k] for s in samples]).astype(np.float32)) for k in S.INPUT_NAMES]


class NetTest(unittest.TestCase):
    def test_sizes_within_ten_percent(self):
        for size in N.SIZES:
            n = N.parameter_count(N.build(size))
            self.assertLess(abs(n - N.SIZE_TARGETS[size]) / N.SIZE_TARGETS[size], 0.10, (size, n))

    def test_forward_shapes_and_padding_is_ignored(self):
        torch.manual_seed(0)
        g = S.Grid()
        a, c = lines(FIX / "v2" / "junction-a" / "samples.jsonl")
        v1 = lines(FIX / "v1" / "de-city-2500-s1" / "samples.jsonl")[0]
        samples = [S.tensorize(x, g) for x in (a, c, v1)]
        for head, k in (("single", 1), ("multi", 4), ("flow2", 4)):
            net = N.build("100k", head=head, modes=4, steps=g.steps).eval()
            inputs = batch_of(samples)
            traj, logits = net(*inputs)
            self.assertEqual(tuple(traj.shape), (3, k, g.steps, 4))
            self.assertEqual(tuple(logits.shape), (3, k))
            self.assertTrue(bool(torch.isfinite(traj).all()))
            # Garbage where the masks say nothing is: the same output.
            noisy = [x.clone() for x in inputs]
            names = list(S.INPUT_NAMES)
            for data, mask in (("map_pts", "map_mask"), ("obj_pts", "obj_mask")):
                m = noisy[names.index(mask)] < 0.5
                noisy[names.index(data)][m] = 37.0
            for data, mask in (("light", "light_mask"), ("junction", "junction_mask"), ("conflict", "conflict_mask")):
                m = noisy[names.index(mask)] < 0.5
                noisy[names.index(data)][m] = -11.0
            noisy[names.index("goal")][noisy[names.index("goal_mask")] < 0.5] = 5.0
            # Attributes of empty map and object tokens too.
            for attr, mask in (("map_attr", "map_mask"), ("obj_attr", "obj_mask")):
                empty = noisy[names.index(mask)].amax(-1) < 0.5
                noisy[names.index(attr)][empty] = 9.0
            t2, l2 = net(*noisy)
            torch.testing.assert_close(traj, t2, atol=1e-5, rtol=1e-5)
            torch.testing.assert_close(logits, l2, atol=1e-5, rtol=1e-5)

    def test_flow2_has_the_multi_budget(self):
        # The fair comparison: flow2 at a preset size within 1 % of multi's parameters (6 modes), any K.
        for size in N.SIZES:
            multi = N.parameter_count(N.build(size, head="multi", modes=6))
            for k in (6, 12):
                n = N.parameter_count(N.build(size, head="flow2", modes=k))
                self.assertLess(abs(n - multi) / multi, 0.01, (size, k, n, multi))

    def test_winner_takes_all(self):
        target = torch.zeros(2, 3, 4)
        target[..., 0] = torch.tensor([1.0, 2.0, 3.0])
        tmask = torch.ones(2, 3)
        traj = torch.zeros(2, 2, 3, 4)
        traj[:, 0] = target + torch.tensor([0.0, 5.0, 0.0, 0.0])       # 5 m off
        traj[:, 1] = target + torch.tensor([0.0, 0.1, 0.0, 0.0])       # 0.1 m off: the winner
        traj.requires_grad_(True)
        logits = torch.zeros(2, 2, requires_grad=True)
        loss, terms = N.loss_terms(traj, logits, target, tmask, detail=True)
        loss.backward()
        self.assertEqual(float(traj.grad[:, 0].abs().sum()), 0.0)        # the loser gets no regression gradient
        self.assertGreater(float(traj.grad[:, 1].abs().sum()), 0.0)
        self.assertGreater(float(logits.grad[:, 1].neg().min()), 0.0)    # its logit is pushed up
        self.assertAlmostEqual(terms["pos"], 0.5 * 0.1 ** 2, places=6)
        self.assertAlmostEqual(terms["cls"], math.log(2), places=5)
        # A sample without a valid target point does not count.
        loss2, _ = N.loss_terms(traj.detach(), logits.detach(), target, torch.tensor([[1.0, 1, 1], [0, 0, 0]]))
        loss1, _ = N.loss_terms(traj.detach()[:1], logits.detach()[:1], target[:1], tmask[:1])
        self.assertAlmostEqual(float(loss2), float(loss1), places=6)

    def test_sample_weights(self):
        # One mode; sample 0 is 0.1 m off sideways (smooth L1: 0.5 * 0.1^2), sample 1 is 2 m off (2 - 0.5).
        target = torch.zeros(2, 3, 4)
        traj = torch.zeros(2, 1, 3, 4)
        traj[0, 0, :, 1], traj[1, 0, :, 1] = 0.1, 2.0
        tmask, logits = torch.ones(2, 3), torch.zeros(2, 1)
        plain, _ = N.loss_terms(traj, logits, target, tmask)
        self.assertAlmostEqual(float(plain), (0.005 + 1.5) / 2, places=6)
        weighted, _ = N.loss_terms(traj, logits, target, tmask, weight=torch.tensor([3.0, 1.0]))
        self.assertAlmostEqual(float(weighted), (3 * 0.005 + 1.5) / 4, places=6)
        stack_s = np.array([-1.0, 0.0, 0.5, 1.0, 1.5])
        w = T.sample_weights({"stack_s": stack_s}, np.arange(5), {"w_handover": 2.0, "handover_s": 1.0})
        np.testing.assert_allclose(w, [1, 2, 2, 2, 1])
        self.assertIsNone(T.sample_weights({"stack_s": stack_s}, np.arange(5), {"w_handover": 1.0, "handover_s": 1.0}))


class BaselineMetricTest(unittest.TestCase):
    def test_baselines(self):
        times = np.array([1.0, 2.0])
        cv = N.cv_straight(np.array([5.0]), times)
        np.testing.assert_allclose(cv[0, :, 0], [5, 10])
        # A quarter circle of radius 10 from (0, 0) to the left, starting 10 m behind.
        s = np.linspace(0, 10 * math.pi / 2, 30)
        route = np.vstack([[[-10.0, 0.0]], np.stack([10 * np.sin(s / 10), 10 * (1 - np.cos(s / 10))], 1)])
        rc = N.route_cv(np.array([5.0]), route[None], np.array([len(route)]), times)
        r = np.linalg.norm(rc[0, :, :2] - np.array([0.0, 10.0]), axis=1)
        np.testing.assert_allclose(r, 10.0, atol=0.05)                    # on the arc
        np.testing.assert_allclose(rc[0, :, 2], [0.5, 1.0], atol=0.06)    # heading = arc length / radius
        self.assertEqual(rc[0, 1, 3], 5.0)

    def test_errors_and_stop_compliance(self):
        times = 0.5 * np.arange(1, 17)
        target = np.zeros((2, 16, 4))
        target[..., 0] = np.minimum(5 * times, 20.0)            # stops 20 m ahead
        target[1, :, 2] = math.pi / 2                           # second sample heads left
        pred = target.copy()
        pred[..., 1] += 1.0                                     # 1 m to the left in the ego frame
        mask = np.ones((2, 16))
        mask[1, 8:] = 0                                         # the second reaches 4 s only
        s = MX.summary(pred, target, mask, times)
        self.assertAlmostEqual(s["ade"], 1.0)
        self.assertEqual((s["n_1"], s["n_3"], s["n_5"], s["n_8"]), (2, 2, 1, 1))
        self.assertAlmostEqual(s["lat"], 0.5)                   # across the first target's yaw, along the second's
        self.assertAlmostEqual(s["lon"], 0.5)
        route = np.stack([np.arange(-20, 121, 2.0), np.zeros(71)], 1)[None].repeat(2, 0)
        over = target.copy()
        over[0, :, 0] = 5 * times                               # runs past the line at 20 m
        st = MX.stop_compliance(over, target, mask, route, np.array([71, 71]), np.array([1, 0]), np.array([19.5, -1.0]))
        self.assertEqual(st["n"], 1)
        self.assertEqual((st["target_cross"], st["pred_cross"], st["violation"]), (0.0, 1.0, 1.0))
        self.assertAlmostEqual(st["overshoot_m"], 40 - 19.5)
        self.assertEqual(st["by_reason"]["light"]["n"], 1)
        self.assertEqual(st["by_reason"]["yield"]["n"], 0)


class EndToEndTest(unittest.TestCase):
    def test_one_step_eval_report_and_onnx_on_the_fixtures(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            tmp = pathlib.Path(tmp)
            S.build_cache([FIX], tmp / "cache", log=lambda *_: None)
            run = tmp / "run"
            quiet = lambda *_: None
            T.open_run(run, tmp / "cache", log=quiet)
            plan = T.plan_of("tiny")
            cfg = T.train_cfg(plan)
            for entry in plan["entries"]:
                summary = T.train_entry(run, entry, cfg, device="cpu", log=quiet)
                self.assertEqual(summary["steps"], 1)
            base = T.eval_baselines(run, log=quiet)
            self.assertEqual(set(base), {"cv_straight", "route_cv"})
            for entry in plan["entries"]:
                ev = T.eval_entry(run, entry["name"], device="cpu", log=quiet)
                self.assertGreater(ev["all"]["n"], 0)
                self.assertEqual(set(ev["situations"]), set(S.SITUATIONS))
                lat = T.export_entry(run, entry["name"], calls=20, log=quiet)
                self.assertTrue(lat["parity"]["ok"], lat["parity"])
                self.assertEqual(lat["parity"]["metadata"]["steps"], "16")
            self.assertIn("min_of_k", T.read_json(run / "entries" / "multi-100k" / "eval.json"))
            # Resumable: a second call skips.
            self.assertEqual(T.train_entry(run, plan["entries"][0], cfg, device="cpu", log=quiet)["steps"], 1)
            from traj import report
            path = report.write(run)
            self.assertIn("route_cv", path.read_text(encoding="utf-8"))
            for fig in ("displacement_vs_time.png", "situations_fde.png", "examples.png"):
                self.assertTrue((run / "report" / fig).exists(), fig)

    def test_point_one_second_grid(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            info = S.build_cache([FIX], pathlib.Path(tmp) / "c", S.Grid(step=0.1), log=lambda *_: None)
            arrays, _ = S.load_cache(pathlib.Path(tmp) / "c", mmap=False)
            self.assertEqual(arrays["target"].shape[1:], (80, 4))
            self.assertEqual(info["future_upsampled_from"], [0.5])           # v1 interpolated, and said so
            v2 = np.asarray(arrays["version"]) == 2
            self.assertTrue(bool((np.asarray(arrays["target_mask"])[v2].sum(1) == 80).all()))
            net = N.build("100k", steps=80)
            traj, _ = net(*[torch.from_numpy(np.asarray(arrays[k][:2], dtype=np.float32)) for k in S.INPUT_NAMES])
            self.assertEqual(tuple(traj.shape), (2, 1, 80, 4))

    @unittest.skipUnless(torch.cuda.is_available(), "no CUDA")
    def test_gpu_step_matches_the_cpu(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            tmp = pathlib.Path(tmp)
            S.build_cache([FIX], tmp / "cache", log=lambda *_: None)
            out = {}
            for dev in ("cpu", "cuda"):
                run = tmp / dev
                T.open_run(run, tmp / "cache", log=lambda *_: None)
                plan = T.plan_of("tiny")
                cfg = T.train_cfg(plan, {"max_steps": 3, "epochs": 3})
                T.train_entry(run, plan["entries"][0], cfg, device=dev, log=lambda *_: None)
                net, _ = T.load_model(run / "entries" / "single-100k" / "model.pt")
                out[dev] = {k: v for k, v in net.state_dict().items()}
            for k in out["cpu"]:
                torch.testing.assert_close(out["cpu"][k], out["cuda"][k], atol=1e-4, rtol=1e-3)


class HeadsUnchangedTest(unittest.TestCase):
    def test_single_and_multi_outputs_match_the_saved_ones(self):
        # fixtures/heads_golden.json: the outputs of the single and multi heads (seed 0, 100k, K 4,
        # one CPU thread) written before the flow head existed; same seed, same weights, same bytes.
        raw = json.loads((FIX / "heads_golden.json").read_text(encoding="utf-8"))
        golden = {k: np.asarray(v["values"], np.float32).reshape(v["shape"]) for k, v in raw.items()}
        g = S.Grid()
        a, c = lines(FIX / "v2" / "junction-a" / "samples.jsonl")
        v1 = lines(FIX / "v1" / "de-city-2500-s1" / "samples.jsonl")[0]
        inputs = batch_of([S.tensorize(x, g) for x in (a, c, v1)])
        threads = torch.get_num_threads()
        torch.set_num_threads(1)
        try:
            for head in ("single", "multi"):
                torch.manual_seed(0)
                net = N.build("100k", head=head, modes=4, steps=g.steps).eval()
                with torch.no_grad():
                    traj, logits = net(*inputs)
                self.assertTrue(np.array_equal(traj.numpy(), golden[f"{head}_traj"]), head)
                self.assertTrue(np.array_equal(logits.numpy(), golden[f"{head}_logits"]), head)
                self.assertFalse(any("anchors" in k or "flow" in k for k in net.state_dict()), head)
        finally:
            torch.set_num_threads(threads)


TIMES = 0.5 * np.arange(1, 17)


def two_branch_targets(offset=0.3):
    """40 futures from one scene: x = 10 t, v = 10; the lateral position (offset + side e) (t / 8)^2
    with side -1 or +1 and e in 0.7 ... 0.9 (4 of each), so the branches end at offset +- 0.8 m on
    average and the mean of all ends is the offset."""
    rows = []
    for side in (1.0, -1.0):
        for e in (0.7, 0.75, 0.8, 0.85, 0.9):
            for _ in range(4):
                c = offset + side * e
                t = np.zeros((16, 4), np.float32)
                t[:, 0] = 10 * TIMES
                t[:, 1] = c * (TIMES / 8) ** 2
                t[:, 2] = np.arctan2(2 * c * TIMES / 64, 10.0)
                t[:, 3] = 10.0
                rows.append(t)
    return torch.from_numpy(np.stack(rows))


def tiny_net(head, modes=2):
    return N.build(None, head=head, modes=modes, steps=16, dim=16, layers=1, heads=2, ff=32, sub=16, hidden=64)


class FlowTest(unittest.TestCase):
    def fit(self, net, inputs, target, steps):
        tmask = torch.ones(target.shape[:2])
        cfg = dict(T.TRAIN_DEFAULTS)
        opt = torch.optim.Adam(net.parameters(), lr=3e-3)
        for _ in range(steps):
            loss, _ = N.training_loss(net, inputs, target, tmask, cfg)
            opt.zero_grad()
            loss.backward()
            opt.step()
        return net.eval()

    def test_two_branches_flow_keeps_both_single_takes_the_mean(self):
        torch.manual_seed(3)
        target = two_branch_targets()
        small = S.Grid(route_chunks=2, lane_chunks=1, objects=2, lights=1, junctions=1, conflicts=1)
        scene = S.tensorize(lines(FIX / "v1" / "de-city-2500-s1" / "samples.jsonl")[0], small)
        inputs = batch_of([scene] * len(target))
        # k-means of the two branches: the branch means, (80, 0.3 + 0.8) and (80, 0.3 - 0.8) at the end.
        anchors = N.kmeans_anchors(target.numpy(), np.ones((len(target), 16)), 2)
        ends = sorted(float(a[-1, 1]) for a in anchors)
        np.testing.assert_allclose(ends, [-0.5, 1.1], atol=1e-5)
        np.testing.assert_allclose(anchors[:, -1, 0], [80.0, 80.0], atol=1e-4)
        flow = tiny_net("flow")
        flow.set_anchors(anchors)
        self.fit(flow, inputs, target, 300)
        single = self.fit(tiny_net("single"), inputs, target, 600)
        with torch.no_grad():
            ft, fl = flow(*[x[:1] for x in inputs])
            st, _ = single(*[x[:1] for x in inputs])
        # Smooth L1 (beta 1 m) with every end within 0.9 m of 0.3: the single head's best answer is the mean.
        self.assertAlmostEqual(float(st[0, 0, -1, 1]), 0.3, delta=0.1)
        self.assertAlmostEqual(float(st[0, 0, -1, 0]), 80.0, delta=1.0)
        f_ends = sorted(float(y) for y in ft[0, :, -1, 1])
        np.testing.assert_allclose(f_ends, [-0.5, 1.1], atol=0.15)
        np.testing.assert_allclose(ft[0, :, -1, 0].numpy(), [80.0, 80.0], atol=1.0)
        p = torch.softmax(fl[0], 0).numpy()
        print(f"\ntwo branches (ends at -0.5 and 1.1 m, mean 0.3 m): single {float(st[0, 0, -1, 1]):.3f} m, "
              f"flow {f_ends[0]:.3f} / {f_ends[1]:.3f} m, mode probabilities {np.round(p, 3).tolist()}")
        self.assertTrue(np.all((p > 0.3) & (p < 0.7)), p)                    # 20 futures each side


def straight_scene(objects=(), stop=None, v=10.0):
    d = {"v": 2, "t": 0.0, "ego": {"v": v}, "route": [[float(x), 0.0] for x in range(-20, 121, 2)],
         "objects": [list(o) for o in objects], "stop": stop or {"reason": 0, "distance_m": -1.0}}
    return S.tensorize(d, S.Grid())


def braking(v0, stop_at):
    """[16, 4]: constant deceleration from v0 to stand still at x = stop_at (straight ahead)."""
    a = v0 * v0 / (2 * stop_at)
    t = np.minimum(TIMES, v0 / a)
    out = np.zeros((16, 4))
    out[:, 0] = v0 * t - 0.5 * a * t * t
    out[:, 3] = v0 - a * t
    return out


class ScorerTest(unittest.TestCase):
    # Candidates from 10 m/s: A keeps 10 m/s (80 m in 8 s), B stops at 25 m (2 m/s^2), C stops at
    # 35 m (1.43 m/s^2). The network likes A most.
    def setUp(self):
        from traj import scorer as SC
        self.SC = SC
        a = np.zeros((16, 4))
        a[:, 0], a[:, 3] = 10 * TIMES, 10.0
        self.cands = np.stack([a, braking(10, 25), braking(10, 35)])
        self.logits = np.array([2.0, 0.0, 1.0])

    def test_red_line(self):
        # The line 30 m ahead of the front bumper: A passes it by 50 m, C by 5 m, B stays 5 m short.
        arrays = straight_scene(stop={"reason": 1, "distance_m": 30.0})
        r = self.SC.pick(self.cands, self.logits, TIMES, arrays)
        np.testing.assert_allclose(r["details"]["overshoot_m"], [50.0, -5.0, 5.0], atol=1e-6)
        self.assertEqual((r["top"], r["index"]), (0, 1))

    def test_stopped_lead(self):
        # A car (4.6 x 1.9 m) standing with its centre 40 m ahead: its rear at 37.7 m; the ego's bumper
        # (5.2 m ahead of base_link) reaches it when base_link passes 32.5 m. A: 10 t > 32.5 first at
        # 3.5 s. C: 10 t - t^2 / 1.4 > 32.5 first at 5.5 s (32.14 m at 5 s). B stands at 25 m, and
        # 32.5 - x(t) >= 2 + v(t) at every point (27.75 >= 11 at 0.5 s, 7.5 >= 2 standing).
        arrays = straight_scene(objects=[(40.0, 0.0, 0.0, 0.0, 4.6, 1.9, 0.0, 0, 7)])
        r = self.SC.pick(self.cands, self.logits, TIMES, arrays)
        np.testing.assert_allclose(r["details"]["collide_t"][[0, 2]], [3.5, 5.5])
        self.assertTrue(math.isnan(r["details"]["collide_t"][1]))
        self.assertEqual(r["details"]["headway_short_m"][1], 0.0)
        self.assertEqual(r["index"], 1)

    def test_nothing_to_say_keeps_the_top_mode(self):
        # The lead drives off at 10 m/s (the gap stays 32.5 m, need 12 m); a standing car in the next
        # lane (3.7 m left: 3.7 > 1.25 + 0.95) is not in the way: A, the top mode, is kept.
        arrays = straight_scene(objects=[(40.0, 0.0, 0.0, 10.0, 4.6, 1.9, 0.0, 0, 7), (20.0, 3.7, 0.0, 0.0, 4.6, 1.9, 0.0, 0, 8)])
        r = self.SC.pick(self.cands, self.logits, TIMES, arrays)
        self.assertTrue(np.isnan(r["details"]["collide_t"]).all())
        self.assertEqual(r["details"]["headway_short_m"][0], 0.0)
        self.assertEqual(r["index"], 0)


class FlowExportTest(unittest.TestCase):
    def flow_net(self):
        torch.manual_seed(5)
        g = S.Grid()
        net = N.build("100k", head="flow", modes=12, steps=g.steps, flow_steps=3)
        net.set_anchors(np.random.default_rng(0).normal(size=(12, 16, 4)).astype(np.float32) * np.array(N.OUT_SCALE, np.float32))
        with torch.no_grad():
            net.flow.net[-1].weight.mul_(30.0)                 # a field that moves the candidates
        return net.eval(), g

    def test_onnx_matches_torch(self):
        import onnx
        import onnxruntime as ort
        net, g = self.flow_net()
        a, c = lines(FIX / "v2" / "junction-a" / "samples.jsonl")
        v1 = lines(FIX / "v1" / "de-city-2500-s1" / "samples.jsonl")[0]
        inputs = batch_of([S.tensorize(x, g) for x in (a, c, v1)])
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            path = T.export(net, pathlib.Path(tmp) / "flow.onnx", [x[:2] for x in inputs], g)
            ops = {n.op_type for n in onnx.load(str(path)).graph.node}
            self.assertNotIn("Loop", ops)
            session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            for n in (1, 3):
                feeds = {k: x[:n].numpy() for k, x in zip(S.INPUT_NAMES, inputs)}
                traj, logits = session.run(list(S.OUTPUT_NAMES), feeds)
                with torch.no_grad():
                    tt, tl = net(*[x[:n] for x in inputs])
                moved = float((tt - net.anchors).abs().max())
                self.assertGreater(moved, 0.1)                 # the steps do something
                diff = float(np.abs(traj - tt.numpy()).max())
                self.assertLessEqual(diff, 1e-4, n)
                self.assertLessEqual(float(np.abs(logits - tl.numpy()).max()), 1e-4, n)
                print(f"\nflow ONNX vs torch, batch {n}: traj {diff:.2e}, candidates moved up to {moved:.1f} from the anchors")

    def test_cpu_batch_one_decision_latency(self):
        # The closed loop's decision: tensorize the scene, the network (one thread), the scorer.
        from traj import scorer as SC
        net, g = self.flow_net()
        d = lines(FIX / "v2" / "junction-a" / "samples.jsonl")[0]
        threads = torch.get_num_threads()
        torch.set_num_threads(1)
        try:
            times = []
            for i in range(60):
                t0 = time.perf_counter()
                arrays = S.tensorize(d, g)
                inputs = [torch.from_numpy(np.asarray(arrays[k], dtype=np.float32)[None]) for k in S.INPUT_NAMES]
                with torch.no_grad():
                    traj, logits = net(*inputs)
                SC.pick(traj[0].numpy(), logits[0].numpy(), g.times, arrays)
                if i >= 10:
                    times.append(time.perf_counter() - t0)
        finally:
            torch.set_num_threads(threads)
        ms = 1000 * np.asarray(times)
        print(f"\nflow K 12, 3 steps, CPU 1 thread, batch 1: median {np.median(ms):.1f} ms, max {ms.max():.1f} ms")
        self.assertLessEqual(float(np.median(ms)), 50.0)


class Flow2Test(unittest.TestCase):
    fit = FlowTest.fit

    def test_two_branches(self):
        torch.manual_seed(3)
        target = two_branch_targets()
        small = S.Grid(route_chunks=2, lane_chunks=1, objects=2, lights=1, junctions=1, conflicts=1)
        scene = S.tensorize(lines(FIX / "v1" / "de-city-2500-s1" / "samples.jsonl")[0], small)
        inputs = batch_of([scene] * len(target))
        net = tiny_net("flow2")
        net.set_anchors(N.kmeans_anchors(target.numpy(), np.ones((len(target), 16)), 2))
        self.fit(net, inputs, target, 300)
        with torch.no_grad():
            ft, fl = net(*[x[:1] for x in inputs])
        ends = sorted(float(y) for y in ft[0, :, -1, 1])
        p = torch.softmax(fl[0], 0).numpy()
        print(f"\nflow2 two branches (ends at -0.5 and 1.1 m): {ends[0]:.3f} / {ends[1]:.3f} m, mode probabilities {np.round(p, 3).tolist()}")
        np.testing.assert_allclose(ends, [-0.5, 1.1], atol=0.15)
        np.testing.assert_allclose(ft[0, :, -1, 0].numpy(), [80.0, 80.0], atol=1.0)
        self.assertTrue(np.all((p > 0.3) & (p < 0.7)), p)                    # 20 futures each side

    def test_the_candidate_follows_the_standing_car(self):
        # From 10 m/s, a car standing 30 m or 60 m ahead; the future brakes evenly to stand 10 m short
        # of the car's centre: 20 m (2.5 m/s^2, standing from 4 s) or 50 m (1 m/s^2: 80 - 32 = 48 m at 8 s).
        # One anchor: the mean of the two, ending at 34 m, so only the scene can move the candidate.
        torch.manual_seed(4)
        near = straight_scene(objects=[(30.0, 0.0, 0.0, 0.0, 4.6, 1.9, 0.0, 0, 7)])
        far = straight_scene(objects=[(60.0, 0.0, 0.0, 0.0, 4.6, 1.9, 0.0, 0, 7)])
        target = torch.from_numpy(np.stack([braking(10, 20)] * 20 + [braking(10, 50)] * 20).astype(np.float32))
        np.testing.assert_allclose(target[[0, -1], -1, 0].numpy(), [20.0, 48.0], atol=1e-4)
        inputs = batch_of([near] * 20 + [far] * 20)
        net = tiny_net("flow2", modes=1)
        anchors = N.kmeans_anchors(target.numpy(), np.ones((len(target), 16)), 1)
        self.assertAlmostEqual(float(anchors[0, -1, 0]), 34.0, places=3)
        net.set_anchors(anchors)
        self.fit(net, inputs, target, 300)
        with torch.no_grad():
            ft, _ = net(*[x[[0, -1]] for x in inputs])
        ends = ft[:, 0, -1, 0].numpy()
        print(f"\nflow2 standing car at 30 / 60 m: candidate ends at {ends[0]:.2f} / {ends[1]:.2f} m (want 20 / 48 m)")
        np.testing.assert_allclose(ends, [20.0, 48.0], atol=1.5)


class Flow2ExportTest(unittest.TestCase):
    def flow2_net(self, size="100k"):
        torch.manual_seed(5)
        g = S.Grid()
        net = N.build(size, head="flow2", modes=12, steps=g.steps, flow_steps=3)
        net.set_anchors(np.random.default_rng(0).normal(size=(12, 16, 4)).astype(np.float32) * np.array(N.OUT_SCALE, np.float32))
        with torch.no_grad():
            net.flow.out.weight.mul_(10.0)                     # a field that moves the candidates
        return net.eval(), g

    def test_onnx_matches_torch(self):
        import onnx
        import onnxruntime as ort
        net, g = self.flow2_net()
        a, c = lines(FIX / "v2" / "junction-a" / "samples.jsonl")
        v1 = lines(FIX / "v1" / "de-city-2500-s1" / "samples.jsonl")[0]
        inputs = batch_of([S.tensorize(x, g) for x in (a, c, v1)])
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            path = T.export(net, pathlib.Path(tmp) / "flow2.onnx", [x[:2] for x in inputs], g)
            ops = {n.op_type for n in onnx.load(str(path)).graph.node}
            self.assertNotIn("Loop", ops)
            session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
            for n in (1, 3):
                feeds = {k: x[:n].numpy() for k, x in zip(S.INPUT_NAMES, inputs)}
                traj, logits = session.run(list(S.OUTPUT_NAMES), feeds)
                with torch.no_grad():
                    tt, tl = net(*[x[:n] for x in inputs])
                moved = float((tt - net.anchors).abs().max())
                self.assertGreater(moved, 0.1)
                self.assertGreater(float(tl.std()), 0.0)
                diff = float(np.abs(traj - tt.numpy()).max())
                self.assertLessEqual(diff, 1e-4, n)
                self.assertLessEqual(float(np.abs(logits - tl.numpy()).max()), 1e-4, n)
                print(f"\nflow2 ONNX vs torch, batch {n}: traj {diff:.2e}, candidates moved up to {moved:.1f} from the anchors")

    def test_cpu_batch_one_decision_latency(self):
        # The closed loop's decision at the size to be trained: tensorize, the network (one thread), the scorer.
        from traj import scorer as SC
        net, g = self.flow2_net("300k")
        d = lines(FIX / "v2" / "junction-a" / "samples.jsonl")[0]
        threads = torch.get_num_threads()
        torch.set_num_threads(1)
        try:
            times = []
            for i in range(60):
                t0 = time.perf_counter()
                arrays = S.tensorize(d, g)
                inputs = [torch.from_numpy(np.asarray(arrays[k], dtype=np.float32)[None]) for k in S.INPUT_NAMES]
                with torch.no_grad():
                    traj, logits = net(*inputs)
                SC.pick(traj[0].numpy(), logits[0].numpy(), g.times, arrays)
                if i >= 10:
                    times.append(time.perf_counter() - t0)
        finally:
            torch.set_num_threads(threads)
        ms = 1000 * np.asarray(times)
        print(f"\nflow2 300k K 12, 3 steps, CPU 1 thread, batch 1: median {np.median(ms):.1f} ms, max {ms.max():.1f} ms")
        self.assertLessEqual(float(np.median(ms)), 50.0)


if __name__ == "__main__":
    unittest.main()
