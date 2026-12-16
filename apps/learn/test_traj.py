"""Checks of the stage B trajectory pipeline (traj/). From apps/learn:
    .venv-cuda\\Scripts\\python -m unittest -v test_traj      (the GPU environment)
    .venv\\Scripts\\python -m unittest -v test_traj           (the CPU-only one)
Reading C7 samples (docs/42): real v1 lines and hand-made v2 fixtures (traj/fixtures), masks of
the fields v1 lacks, resampling of the future and of the object past, the cache (duplicate files
and lines, groups, a split by group), the network (sizes, padding that does not change the
output, the winner-takes-all loss), the baselines, the metrics (lateral and longitudinal errors,
stop compliance), and one training step, evaluation, report and ONNX round trip on the fixtures.

검증 수준: 구성요소 시험  [scene](traj/scene.py) [metrics](traj/metrics.py) [nets](traj/nets.py) [train](traj/train.py)
"""
import dataclasses
import json
import math
import pathlib
import re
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

class DecisionTest(unittest.TestCase):
    def test_spo_compares_the_entire_choice_with_keep(self):
        """차로 유지 대비 전체 행동 후보의 손실 비교"""
        from traj.options import spo_loss
        # Two objectives. Action one wins the first, KEEP wins the second.
        gains = torch.tensor([[[3., -1.], [1., -4.]]])
        self.assertEqual(spo_loss(gains, gains).item(), 0.)
        self.assertEqual(spo_loss(torch.zeros_like(gains), gains).item(), (3. + 4.)/2)

    def test_recorded_following_state_uses_bumpers_of_aligned_vehicles(self):
        """진행 방향이 일치하는 차량의 범퍼 기준 간격 계산"""
        from traj.options import observed_lead
        raw = {"route": [[-10., 0.], [100., 0.]],
               "ego": {"v": 12., "set_speed": 16., "speed_limit": 15., "size": {"front_m": 5.}},
               "objects": [[10., 0., math.pi, 8., 4., 2., 0., 0, 1],
                           [20., 4.5, 0., 7., 4., 2., 0., 0, 2],
                           [36., 0., 0., 9., 12., 2., 0., 2, 3]]}
        track, state = observed_lead(raw)
        self.assertEqual(track, 3)
        self.assertEqual(state["lead_gap_m"], 25.)
        self.assertEqual(state["lead_speed_mps"], 9.)
        self.assertTrue(state["lead_trailer"])

    def test_two_hot_preserves_the_expected_change_in_physical_units(self):
        """두 구간에 나눈 확률로 원래 물리량의 기댓값 복원"""
        import torch
        from traj.options import two_hot
        impacts = torch.tensor([[-20., 10., 0., .04], [.66, 0., -1., 1.6], [.123, -7., -.001, 45.]])
        support, distribution = two_hot(impacts, torch.ones(len(impacts), dtype=torch.bool))
        torch.testing.assert_close(distribution.sum(-1), torch.ones_like(impacts))
        torch.testing.assert_close((distribution * support).sum(-1), impacts)

    def test_same_ego_path_preserves_factual_traffic(self):
        """자차 경로를 바꾸지 않으면 실제 교통 궤적 유지"""
        from traj import counterfactual, response, scorer
        grid = S.Grid(step=.5, horizon=4.)
        future = [[t, t*10, 0., 0., 10.] for t in grid.times]
        raw = {"route": [[-20., 0.], [150., 0.]], "lanes": [], "ego": {"v": 10.},
               "objects": [[-16., 0., 0., 12., 4., 2., 0., 0, 1]],
               "objects_past": {}, "lights": [], "junctions": []}
        arrays = scorer.scoring_inputs(dict(raw, v=3), grid)
        logged = dict(raw, future=future, objects_future_info={"1": [4., 2., 0]},
                      objects_future={"1": [[t, -16.+t*12, 0., 0., 12.] for t in grid.times]})
        paths = np.asarray(future)[None, :, 1:]
        world, alt, lost, braking = counterfactual.traffic(logged, paths, grid, arrays,
                                                           response.Following().eval())
        np.testing.assert_allclose(alt["obj_c"][0], world["obj_c"])
        np.testing.assert_allclose(lost, 0., atol=1e-6)
        np.testing.assert_allclose(braking, 0., atol=1e-6)

    def test_following_response_to_a_closer_or_slower_leader(self):
        """앞차가 가까워지거나 느려질 때 뒤차 반응 비교"""
        from traj import response
        args = [np.full(4, x) for x in (15., 0., 0., 4.)]
        x = response.features(*args, np.array([np.inf, 30., 10., 10.]), np.array([0., 10., 10., 5.]))
        prediction = response.Following()(torch.as_tensor(x, dtype=torch.float32))
        self.assertTrue((prediction[1:] <= prediction[:-1]).all())


class ReadTest(unittest.TestCase):
    def test_v1_line_masks_what_v1_lacks(self):
        """초기 기록 형식에 없는 입력을 학습에서 제외"""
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
        """확장 기록 형식의 차량과 도로 상태 해석"""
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
        """다른 시간 간격의 과거 관측과 미래 경로 보간"""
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
        """경로에 투영한 위치의 진행거리와 방향 산출"""
        route = np.array([[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]])
        s, lat, head = S.route_project(np.array([[5.0, 1.0], [11.0, 5.0], [10.0, 15.0], [-3.0, 0.0]]), route)
        np.testing.assert_allclose(s, [5.0, 15.0, 25.0, -3.0])
        np.testing.assert_allclose(lat, [1.0, -1.0, 0.0, 0.0])
        np.testing.assert_allclose(head, [0.0, math.pi / 2, math.pi / 2, 0.0])


ROUTE_G = S.Grid(obj_route=True)


def arc_scene(objects, objects_past=None, radius=20.0, step=0.1, behind=2, ahead=40):
    """A v2 scene whose route is a left arc of the radius about (0, radius), vertices every step rad
    from -behind steps to +ahead steps; the ego at the vertex 0 (the origin), heading along it."""
    phi = step * np.arange(-behind, ahead + 1)
    route = np.stack([radius * np.sin(phi), radius * (1 - np.cos(phi))], 1)
    return {"v": 2, "t": 0.0, "ego": {"v": 5.0}, "route": route.tolist(), "objects": [list(o) for o in objects],
            "objects_past": objects_past or {}, "stop": {"reason": 0, "distance_m": -1.0}}


def on_chord(k, offset, radius=20.0, step=0.1):
    """(x, y, chord heading) of the point offset m left of the midpoint of the chord from vertex k to
    k + 1 of arc_scene's route; and the arc length from vertex 0 to that midpoint along the chords."""
    mid = (k + 0.5) * step
    r = radius * math.cos(step / 2)                                     # the chord's distance from the centre
    x, y = r * math.sin(mid), radius - r * math.cos(mid)
    x, y = x - offset * math.sin(mid), y + offset * math.cos(mid)       # left normal of the chord
    chord = 2 * radius * math.sin(step / 2)
    return x, y, mid, (k + 0.5) * chord


class RouteRelativeTest(unittest.TestCase):
    def test_objects_on_and_beside_an_arc(self):
        # Hand-solved on the chords of a 20 m arc (vertices 0.1 rad apart, chord 2 R sin 0.05 = 1.99917 m):
        # A 1.2 m left of chord 5's midpoint, heading 0.3 rad off the chord; B 3 m right of chord 10's,
        # along it; C on chord -2's midpoint, behind the ego.
        """곡선 중심선 위와 옆 물체의 경로 좌표 구분"""
        ax, ay, ah, a_s = on_chord(5, 1.2)
        bx, by, bh, b_s = on_chord(10, -3.0)
        cx, cy, ch, c_s = on_chord(-2, 0.0)
        self.assertAlmostEqual(a_s, 5.5 * 1.99917, places=4)
        self.assertAlmostEqual(c_s, -1.5 * 1.99917, places=4)
        objs = [(ax, ay, ah + 0.3, 4.0, 4.5, 1.9, 0.0, 0, 1), (bx, by, bh, 6.0, 4.5, 1.9, 0.0, 0, 2),
                (cx, cy, ch, 6.0, 4.5, 1.9, 0.0, 0, 3)]
        s = S.tensorize(arc_scene(objs), ROUTE_G)
        f = s["obj_pts"][:, 0, S.OBJ_PT:]
        order = [int(np.argmin(np.abs(s["obj_pts"][:, 0, 0] * S.POS - x) + np.abs(s["obj_pts"][:, 0, 1] * S.POS - y)
                               + 100 * (s["obj_mask"][:, 0] < 0.5))) for x, y in ((ax, ay), (bx, by), (cx, cy))]
        a, b, c = (f[i] for i in order)
        np.testing.assert_allclose(a, [a_s / S.POS, 1.2 / 4, math.cos(0.3), math.sin(0.3), 1, 1], atol=1e-5)
        np.testing.assert_allclose(b, [b_s / S.POS, -3.0 / 4, 1, 0, 0, 1], atol=1e-5)
        np.testing.assert_allclose(c, [c_s / S.POS, 0, 1, 0, 1, 1], atol=1e-5)
        # The first six columns are those of a grid without the route columns.
        plain = S.tensorize(arc_scene(objs), S.Grid())
        np.testing.assert_array_equal(s["obj_pts"][..., :S.OBJ_PT], plain["obj_pts"])
        self.assertEqual(plain["obj_pts"].shape[-1], S.OBJ_PT)

    def test_past_points_and_a_lateral_clip(self):
        # Object 7 now 30 m right of chord 3's midpoint (-30 / 4 clipped to -5, off the route); its past
        # on the past grid itself: at -0.5 s on chord 1's midpoint, at -1.0 s 0.5 m left of chord -1's.
        """과거 관측점의 횡편차 범위 제한"""
        nx, ny, nh, _ = on_chord(3, -30.0)
        p1x, p1y, p1h, p1_s = on_chord(1, 0.0)
        p2x, p2y, p2h, p2_s = on_chord(-1, 0.5)
        past = {"7": [[-1.0, p2x, p2y, p2h, 5.0], [-0.5, p1x, p1y, p1h, 5.0]]}
        s = S.tensorize(arc_scene([(nx, ny, nh, 5.0, 4.5, 1.9, 0.0, 0, 7)], past), ROUTE_G)
        self.assertEqual(s["obj_mask"][0].tolist(), [1, 1, 1])
        f = s["obj_pts"][0, :, S.OBJ_PT:]
        self.assertAlmostEqual(float(f[0, 1]), -S.ROUTE_LAT_CLIP, places=6)
        self.assertEqual(float(f[0, 4]), 0.0)
        np.testing.assert_allclose(f[1], [p1_s / S.POS, 0, 1, 0, 1, 1], atol=1e-5)
        np.testing.assert_allclose(f[2], [p2_s / S.POS, 0.5 / 4, 1, 0, 1, 1], atol=1e-5)

    def test_fixture_objects_on_a_straight_route(self):
        # junction-a: the route runs along x (y = 0) up to 30 m. Object 11 at (25, 3.4) heading 0: 25 m
        # ahead, 3.4 m left (off the route); its past at -0.5 s at x 21.8. Object 13 at (-15, 0.1): 15 m
        # behind, on the route.
        """직선에서 주변 차량의 경로 기준 위치 확인"""
        a, _ = lines(FIX / "v2" / "junction-a" / "samples.jsonl")
        s = S.tensorize(a, ROUTE_G, S.read_meta(FIX / "v2" / "junction-a"))
        x = s["obj_pts"][:, 0, 0] * S.POS
        o11, o13 = int(np.argmin(np.abs(x - 25))), int(np.argmin(np.abs(x + 15)))
        np.testing.assert_allclose(s["obj_pts"][o11, 0, S.OBJ_PT:], [0.5, 0.85, 1, 0, 0, 1], atol=1e-6)
        np.testing.assert_allclose(s["obj_pts"][o11, 1, S.OBJ_PT:], [21.8 / S.POS, 0.85, 1, 0, 0, 1], atol=1e-6)
        np.testing.assert_allclose(s["obj_pts"][o13, 0, S.OBJ_PT:], [-0.3, 0.025, 1, 0, 1, 1], atol=1e-6)

    def test_no_route_masks_the_route_columns(self):
        """경로가 없을 때 경로 의존 입력 제외"""
        for route in ([], [[3.0, 0.0]], [[3.0, 0.0], [3.0, 0.0]]):
            d = arc_scene([(10.0, 0.0, 0.0, 5.0, 4.5, 1.9, 0.0, 0, 1)])
            d["route"] = route
            s = S.tensorize(d, ROUTE_G)
            self.assertEqual(float(s["obj_mask"][0, 0]), 1.0)
            self.assertEqual(float(np.abs(s["obj_pts"][0, 0, S.OBJ_PT:]).sum()), 0.0, route)
            self.assertAlmostEqual(float(s["obj_pts"][0, 0, 0]), 10.0 / S.POS, places=6)

    def test_policy_makes_the_cache_arrays(self):
        # The closed loop's scene (no future, a pose) and the samples through the cache and through
        # traj_policy.Net, which loads the grid with the model: the same arrays.
        """학습 캐시와 실제 정책의 입력 배열 일치"""
        import sys
        sys.path.insert(0, str(HERE.parent / "sim" / "python"))
        import traj_policy
        a, c = lines(FIX / "v2" / "junction-a" / "samples.jsonl")
        scene = {k: v for k, v in a.items() if k != "future"}
        scene.update(t=13.0, pose=[100.0, 200.0, 0.3])
        scenes = [a, c, scene]
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            tmp = pathlib.Path(tmp)
            (tmp / "src").mkdir()
            (tmp / "src" / "samples.jsonl").write_text("".join(json.dumps(x) + "\n" for x in scenes), encoding="utf-8")
            S.build_cache([tmp / "src"], tmp / "cache", ROUTE_G, log=lambda *_: None)
            arrays, info = S.load_cache(tmp / "cache", mmap=False)
            self.assertTrue(info["grid"]["obj_route"])
            self.assertEqual(info["version"], 2)
            for grid, obj_pt in ((ROUTE_G, S.OBJ_PT + S.OBJ_ROUTE_F), (S.Grid(), S.OBJ_PT)):
                net = N.build("100k", steps=grid.steps, obj_pt=grid.obj_pt)
                path = tmp / f"model-{obj_pt}.pt"
                grid_dict = dataclasses.asdict(grid)
                arch = dict(net.arch)
                if not grid.obj_route:                       # a checkpoint written before these columns
                    del grid_dict["obj_route"]
                    del arch["obj_pt"]
                torch.save({"model": net.state_dict(), "arch": arch, "grid": grid_dict, "format": "ets2-traj-checkpoint",
                            "version": 1}, path)
                policy = traj_policy.Net(str(path), "off")
                self.assertEqual(policy.net.arch["obj_pt"], obj_pt)
                for i, x in enumerate(scenes):
                    got = policy.arrays(x)
                    self.assertEqual(got["obj_pts"].shape[-1], obj_pt)
                    for k in S.INPUT_NAMES:
                        want = np.asarray(arrays[k][i])
                        if k == "obj_pts":
                            want = want[..., :obj_pt]
                        np.testing.assert_array_equal(got[k], want, f"{k} of scene {i}")
                    self.assertEqual(len(policy(x)["traj"]), 16)


class CacheTest(unittest.TestCase):
    def test_duplicates_groups_and_split(self):
        """중복 기록 제거와 동일 주행의 학습 및 평가 분리"""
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
        """모델별 매개변수 수가 설계 규모 범위 안인지 확인"""
        for size in N.SIZES:
            n = N.parameter_count(N.build(size))
            self.assertLess(abs(n - N.SIZE_TARGETS[size]) / N.SIZE_TARGETS[size], 0.10, (size, n))

    def test_forward_shapes_and_padding_is_ignored(self):
        """빈 입력 슬롯이 궤적 예측에 영향을 주지 않음"""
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

    def test_winner_takes_all(self):
        """가장 가까운 궤적 후보에 회귀 기울기 전달"""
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
        """주행 표본과 시점별 가중치가 손실에 반영되는지 확인"""
        target = torch.zeros(2, 3, 4)
        traj = torch.zeros(2, 1, 3, 4)
        traj[0, 0, :, 1], traj[1, 0, :, 1] = 0.1, 2.0
        tmask, logits = torch.ones(2, 3), torch.zeros(2, 1)
        plain, _ = N.loss_terms(traj, logits, target, tmask)
        self.assertAlmostEqual(float(plain), (0.005 + 1.5) / 2, places=6)
        weighted, _ = N.loss_terms(traj, logits, target, tmask, weight=torch.tensor([3.0, 1.0]))
        self.assertAlmostEqual(float(weighted), (3 * 0.005 + 1.5) / 4, places=6)
        # Point weights: the 0.1 m error on the first two points weighs 3, the 2 m error on the last two 1:
        # (3 * 0.005 * 2 + 1.5 * 2) / 8; with the last point masked, (3 * 0.005 * 2 + 1.5) / 7.
        t4, p4 = torch.zeros(1, 4, 4), torch.zeros(1, 1, 4, 4)
        p4[0, 0, :2, 1], p4[0, 0, 2:, 1] = 0.1, 2.0
        pw = torch.tensor([3.0, 3.0, 1.0, 1.0])
        loss, terms = N.loss_terms(p4, torch.zeros(1, 1), t4, torch.ones(1, 4), point_weight=pw, detail=True)
        self.assertAlmostEqual(float(loss), (0.03 + 3.0) / 8, places=6)
        self.assertAlmostEqual(terms["pos"], (0.03 + 3.0) / 8, places=6)
        loss, _ = N.loss_terms(p4, torch.zeros(1, 1), t4, torch.tensor([[1.0, 1, 1, 0]]), point_weight=pw)
        self.assertAlmostEqual(float(loss), (0.03 + 1.5) / 7, places=6)
        loss, _ = N.loss_terms(p4, torch.zeros(1, 1), t4, torch.ones(1, 4))
        self.assertAlmostEqual(float(loss), (0.01 + 3.0) / 4, places=6)
        np.testing.assert_allclose(T.point_weights(TIMES, {"w_near": 4.0, "near_s": 1.0}), [4, 4] + [1] * 14)
        self.assertIsNone(T.point_weights(TIMES, dict(T.TRAIN_DEFAULTS)))
        stack_s = np.array([-1.0, 0.0, 0.5, 1.0, 1.5])
        w = T.sample_weights({"stack_s": stack_s}, np.arange(5), {"w_handover": 2.0, "handover_s": 1.0})
        np.testing.assert_allclose(w, [1, 2, 2, 2, 1])
        self.assertIsNone(T.sample_weights({"stack_s": stack_s}, np.arange(5), {"w_handover": 1.0, "handover_s": 1.0}))


class BaselineMetricTest(unittest.TestCase):
    def test_baselines(self):
        """등속과 경로 추종 기준 모델의 궤적 비교"""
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
        """위치 오차와 정지 사유별 준수율 집계"""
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
        # The executed span (up to 1 s): 1 m off sideways and 0.5 m/s fast there, 3 m off after; a third
        # target that ends at 0.5 s does not reach it.
        far = target[:1].copy()
        far[0, :2, 1], far[0, 2:, 1], far[0, :, 3] = 1.0, 3.0, far[0, :, 3] + 0.5
        short = np.zeros((1, 16))
        short[0, 0] = 1
        e = MX.summary(np.concatenate([far, far]), np.concatenate([target[:1], target[:1]]), np.concatenate([np.ones((1, 16)), short]), times)
        self.assertEqual(e["n_exec"], 1)
        self.assertAlmostEqual(e["ade_exec"], 1.0)
        self.assertAlmostEqual(e["fde_exec"], 1.0)
        self.assertAlmostEqual(e["lat_exec"], 1.0)
        self.assertAlmostEqual(e["lon_exec"], 0.0)
        self.assertAlmostEqual(e["v_mae_exec"], 0.5)
        self.assertAlmostEqual(e["ade_8"], (2 * 1.0 + 14 * 3.0) / 16)
        route = np.stack([np.arange(-20, 121, 2.0), np.zeros(71)], 1)[None].repeat(2, 0)
        over = target.copy()
        over[0, :, 0] = 5 * times                               # runs past the line at 20 m
        st = MX.stop_compliance(over, target, mask, route, np.array([71, 71]), np.array([1, 0]), np.array([20.5, -1.0]))
        self.assertEqual(st["n"], 1)
        self.assertEqual((st["target_cross"], st["pred_cross"], st["violation"]), (0.0, 1.0, 1.0))
        self.assertAlmostEqual(st["overshoot_m"], 40 - 20.5)
        self.assertEqual(st["by_reason"]["light"]["n"], 1)
        crossed = MX.stop_compliance(over, target, mask, route, np.array([71, 71]), np.array([1, 0]), np.array([19.5, -1.0]))
        self.assertEqual((crossed["target_cross"], crossed["violation"]), (1., 0.))
        self.assertEqual(st["by_reason"]["yield"]["n"], 0)


class EndToEndTest(unittest.TestCase):
    def test_one_step_eval_report_and_onnx_on_the_fixtures(self):
        """짧은 학습부터 평가와 재개 및 ONNX 내보내기까지 실행"""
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

    def test_route_columns_cache_and_an_older_model_on_it(self):
        """경로 정보가 추가된 캐시에서 기존 모델과 근거리 가중치 학습을 확인한다."""
        from unittest.mock import patch
        # A model trained on the cache without the route columns, evaluated on the run of a cache with
        # them: it reads the first six columns, which are the same, so its predictions are the same.
        # A model trained on the new cache with the near-point weights reads all twelve.
        quiet = lambda *_: None
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            tmp = pathlib.Path(tmp)
            S.build_cache([FIX], tmp / "old", log=quiet)
            S.build_cache([FIX], tmp / "new", ROUTE_G, log=quiet)
            plan = T.plan_of("tiny")
            entry = plan["entries"][0]
            T.open_run(tmp / "run-old", tmp / "old", log=quiet)
            T.train_entry(tmp / "run-old", entry, T.train_cfg(plan), device="cpu", log=quiet)
            T.open_run(tmp / "run-new", tmp / "new", log=quiet)
            shutil.copy(tmp / "run-old" / "split.json", tmp / "run-new" / "split.json")
            (tmp / "run-new" / "entries" / entry["name"]).mkdir(parents=True)
            shutil.copy(tmp / "run-old" / "entries" / entry["name"] / "model.pt", tmp / "run-new" / "entries" / entry["name"] / "model.pt")
            ev = {r: T.eval_entry(tmp / r, entry["name"], device="cpu", log=quiet) for r in ("run-old", "run-new")}
            self.assertEqual(ev["run-old"]["all"]["ade"], ev["run-new"]["all"]["ade"])
            self.assertIn("ade_exec", ev["run-new"]["all"])
            self.assertTrue(T.export_entry(tmp / "run-new", entry["name"], calls=5, log=quiet)["parity"]["ok"])
            near = {**entry, "name": "near"}
            with patch.object(T, "fit", wraps=T.fit) as fit:
                s = T.train_entry(tmp / "run-new", near, T.train_cfg(plan, {"w_near": 4.0}), device="cpu", log=quiet)
            np.testing.assert_allclose(fit.call_args.kwargs["point_weight"], [4, 4] + [1] * 14)
            self.assertEqual(s["arch"]["obj_pt"], S.OBJ_PT + S.OBJ_ROUTE_F)
            net, data = T.load_model(tmp / "run-new" / "entries" / "near" / "model.pt")
            self.assertTrue(data["grid"]["obj_route"])
            self.assertEqual(net.obj_sub.l1[0].in_features, S.OBJ_PT + S.OBJ_ROUTE_F + S.OBJ_ATTR)

    def test_point_one_second_grid(self):
        """0.1초 간격의 목표 궤적과 예측 길이 일치"""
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
        """같은 학습 단계의 CPU와 GPU 결과 비교"""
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
        """갈림길의 두 경로를 별도로 복원하는지 단일 출력과 비교"""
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


def straight_scene(objects=(), stop=None, v=10.0, lights=(), lanes=(), trailer=None, hitch=0.0):
    ego = {"v": v, "hitch": hitch}
    if trailer:
        ego["trailer"] = dict(zip(("c_m", "l2_m", "length_m"), trailer))
    d = {"v": 2, "t": 0.0, "ego": ego, "route": [[float(x), 0.0] for x in range(-20, 121, 2)],
         "objects": [list(o) for o in objects], "stop": stop or {"reason": 0, "distance_m": -1.0},
         "lights": [list(x) for x in lights], "lanes": [{"rel": None, "kind": "road", "width_m": 3.5, "pts": [list(p) for p in pts]} for pts in lanes]}
    return S.tensorize(d, S.Grid())


def profile(x_of_t, v_of_t):
    """[16, 4] straight-ahead candidate from position and speed functions of the time."""
    out = np.zeros((16, 4))
    out[:, 0] = [x_of_t(t) for t in TIMES]
    out[:, 3] = [v_of_t(t) for t in TIMES]
    return out


def arc(cx, cy, r, s):
    """Points at arc lengths s on a left-turning circle of centre (cx, cy), radius r, starting at (cx, cy - r)
    heading +x."""
    s = np.asarray(s, dtype=np.float64)
    return np.stack([cx + r * np.sin(s / r), cy - r * np.cos(s / r)], -1)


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

    def test_same_bend_with_more_route_samples_keeps_progress_and_cost(self):
        """곡선 표본 밀도가 달라도 진행거리와 경로 비용 유지"""
        distance = 20 * TIMES
        after = np.maximum(distance - 120, 0.)
        path = np.column_stack((distance - .2 * after, .6 * after,
                                np.where(after > 0, math.atan2(.6, .8), 0.), np.full_like(TIMES, 20.)))
        for straight in ([-20, 120], range(-20, 121, 2)):
            route = [[x, 0.] for x in straight] + [[168., 36.]]
            arrays = self.SC.scoring_inputs({"route": route, "ego": {"v": 20.}}, S.Grid())
            costs, facts = self.SC.costs(path[None], np.zeros(1), TIMES, arrays)
            self.assertAlmostEqual(facts["progress_m"][0], 160.)
            self.assertAlmostEqual(costs["route"][0], 0.)

    def test_light_stop_without_its_light_token(self):
        # A light stop 30 m ahead of the front bumper with no light token (no state, no time left):
        # every pass counts. A passes it by 50 m, C by 5 m, B stays 5 m short.
        """신호 정보가 빠져도 정지 지시 반영"""
        arrays = straight_scene(stop={"reason": 1, "distance_m": 30.0})
        r = self.SC.pick(self.cands, self.logits, TIMES, arrays)
        np.testing.assert_allclose(r["details"]["overshoot_m"], [50.0, -5.0, 5.0], atol=1e-6)
        np.testing.assert_array_equal(r["details"]["light_cross"], [1, 0, 1])
        self.assertEqual((r["top"], r["index"]), (0, 1))

    def test_lidar_obstacle_stop_is_kept_by_scorer(self):
        # The legacy input has no obstacle bit. The stop still applies to scoring.
        # A and C cross the obstacle at 30 m, B stops 5 m short.
        """라이다 장애물 정지 지시를 궤적 선택에 반영"""
        arrays = straight_scene(stop={"reason": 6, "distance_m": 30.0})
        self.assertEqual(arrays["stop"][0], 0)
        self.assertAlmostEqual(float(arrays["stop"][6] * S.DIST), 30.0, places=4)
        r = self.SC.pick(self.cands, self.logits, TIMES, arrays)
        np.testing.assert_array_equal(r["details"]["stop_cross"], [1, 0, 1])
        self.assertEqual(r["index"], 1)

    def test_bumper_reaches_signal_without_a_metre_of_overshoot(self):
        """앞범퍼가 정지선에 도달하는 시점 검출"""
        stop = {"reason": 1, "distance_m": 30.0}
        paths = np.stack([profile(lambda t: min(10*t, end), lambda t: 0.) for end in (29.99, 30., 30.5)])
        for lights in ([], [(30., 2, -1.)]):
            arrays = straight_scene(stop=stop, lights=lights)
            _, facts = self.SC.costs(paths, np.zeros(3), TIMES, arrays)
            np.testing.assert_array_equal(facts["light_cross"], [0, 1, 1])
        self.assertFalse(self.SC.signal_reached(0., 0.))

    def test_red_light_timing(self):
        # Red with 2 s left, its line 14 m ahead of the front bumper (the planner stops for it); 10 m/s.
        # W waits: 5 m/s^2 to stand at 10 m at 2 s, stands to 5 s, then 2 m/s^2: x = 10 + (t - 5)^2,
        # past the line by 1 m (15 m) at 5 + sqrt(5) = 7.24 s, long after the red (and the
        # red-amber) ends; at 8 s 19 m, 5 m past the line. R keeps 10 m/s: 15 m at 1.5 s, in the red.
        """같은 정지선에서 통과 시각에 따른 위반 여부 판정"""
        wait = profile(lambda t: 10 * t - 2.5 * t * t if t < 2 else 10.0 if t < 5 else 10 + (t - 5) ** 2,
                       lambda t: 10 - 5 * t if t < 2 else 0.0 if t < 5 else 2 * (t - 5))
        run = profile(lambda t: 10 * t, lambda t: 10.0)
        stop = {"reason": 1, "distance_m": 14.0}
        r = self.SC.pick(np.stack([wait, run]), np.array([0.0, 2.0]), TIMES, straight_scene(stop=stop, lights=[(14.0, 2, 2.0)]))
        np.testing.assert_allclose(r["details"]["overshoot_m"], [5.0, 66.0], atol=1e-6)
        np.testing.assert_array_equal(r["details"]["light_cross"], [0, 1])
        self.assertEqual(r["costs"]["stop"][0], 0.0)
        self.assertAlmostEqual(r["costs"]["stop"][1], 100 + 5 * 66.0, places=4)
        self.assertEqual((r["top"], r["index"]), (1, 0))
        # The time left unknown: the light stopped for is red for the whole horizon.
        r = self.SC.pick(np.stack([wait, run]), np.array([0.0, 2.0]), TIMES, straight_scene(stop=stop, lights=[(14.0, 2, -1.0)]))
        np.testing.assert_array_equal(r["details"]["light_cross"], [1, 1])

    def test_green_turning_amber_and_red(self):
        # Green with 0.15 s left: amber 0.15-3.15 s; at 0.15 s 28.5 m short, less the 0.6 s reaction (6 m)
        # and the 2 m margin 20.5 m: 100 / 41 = 2.44 m/s^2 <= 2.5 stops, so the pass in the amber breaks it.
        # 0.5 s left: amber 0.5-3.5 s; at 0.5 s 25 - 6 - 2 = 17 m: 100 / 34 = 2.94 m/s^2, too close to
        # stop: no break (without the reaction 100 / 46 = 2.17 broke it).
        """녹색에서 황색과 적색으로 바뀌는 시점의 통과 판정"""
        run = profile(lambda t: 10 * t, lambda t: 10.0)[None]
        for left, broken in ((0.15, 1), (0.5, 0), (0.0, 1), (5.0, 0)):
            d = self.SC.check(run[0], TIMES, straight_scene(lights=[(30.0, 8, left)]))
            self.assertEqual(d["light_cross"], broken, left)
        # Red-amber (the sim counts only red) and off lights are no break.
        for state in (4, 0):
            self.assertEqual(self.SC.check(run[0], TIMES, straight_scene(lights=[(30.0, state, 0.5)]))["light_cross"], 0, state)

    def test_objects_follow_their_lane(self):
        # A lane 0-20 m straight along x, then two lanes from (20, 0): straight on to 80 m, and a left
        # turn of radius 20 m (centre (20, 20)). A car at (10, 0) heading +x at 5 m/s: at 8 s 40 m on,
        # 30 m past the fork: straight (50, 0), or 1.5 rad round the turn: (20 + 20 sin 1.5,
        # 20 - 20 cos 1.5) = (39.950, 18.585), heading 1.5 rad. Constant velocity would put it at (50, 0)
        # only.
        """차량별 예상 경로가 각자의 차로를 따르는지 확인"""
        lead = [[float(x), 0.0] for x in range(0, 21, 2)]
        straight = [[float(x), 0.0] for x in range(20, 81, 2)]
        turn = arc(20.0, 20.0, 20.0, np.arange(0, 41, 2.0)).tolist()
        arrays = straight_scene(objects=[(10.0, 0.0, 0.0, 5.0, 4.6, 1.9, 0.0, 0, 7)], v=0.0, lanes=[lead, straight, turn])
        cen, yaw, _, owner, lane = self.SC.predict_objects(arrays, TIMES)
        self.assertEqual(len(cen), 2)
        self.assertTrue(lane.all())
        ends = sorted((tuple(np.round(c[-1], 3)), round(float(h[-1]), 3)) for c, h in zip(cen, yaw))
        np.testing.assert_allclose(ends[0][0], [39.950, 18.585], atol=0.1)
        self.assertAlmostEqual(ends[0][1], 1.5, delta=0.06)
        np.testing.assert_allclose(ends[1][0], [50.0, 0.0], atol=0.05)
        # Braking at 2.5 m/s^2 from 5 m/s on the turn alone (from (20, 0)): stands after 2 s and 5 m,
        # (20 + 20 sin 0.25, 20 - 20 cos 0.25) = (24.948, 0.620), and stays there.
        arrays = straight_scene(objects=[(20.0, 0.0, 0.0, 5.0, 4.6, 1.9, -2.5, 0, 7)], v=0.0, lanes=[turn])
        cen, _, _, _, _ = self.SC.predict_objects(arrays, TIMES)
        np.testing.assert_allclose(cen[0, 3], [24.948, 0.620], atol=0.05)           # 2 s
        np.testing.assert_allclose(cen[0, -1], [24.948, 0.620], atol=0.05)          # 8 s

    def test_trailer_box(self):
        # Standing still with a 13.6 m trailer straight behind (kingpin 0.478 m behind base_link, its
        # front 1.2 m ahead of the kingpin): the body spans x from 0.722 to -12.878 m. A car centred at
        # -10 m (-12.3 to -7.7 m) is inside it; one at -16 m (-18.3 to -13.7 m) is not. Without the
        # trailer the tractor ends 1.0 m behind base_link.
        """트레일러 포함 여부에 따른 충돌 판정 비교"""
        stand = np.zeros((1, 16, 4))
        rig = (0.478, 7.851, 13.6)
        for x, hit_with, hit_without in ((-10.0, True, False), (-16.0, False, False)):
            car = [(x, 0.0, 0.0, 0.0, 4.6, 1.9, 0.0, 0, 7)]
            with_trailer = self.SC.check(stand[0], TIMES, straight_scene(objects=car, v=0.0, trailer=rig))
            without = self.SC.check(stand[0], TIMES, straight_scene(objects=car, v=0.0))
            self.assertEqual(math.isfinite(with_trailer["collide_t"]), hit_with, x)
            self.assertEqual(math.isfinite(without["collide_t"]), hit_without, x)

    def test_double_trailer_sweeps_to_the_side(self):
        # The second kingpin is 9 m behind the tractor. With the tail articulated 90 degrees
        # its rear reaches y=12; straight it reaches x=-21 instead. The lead alone reaches neither.
        """이중 트레일러 후미가 옆으로 쓸리는 범위의 충돌 검출"""
        rig = dict(front_m=-1., rear_m=9., half_width_m=1.25,
                   chassis=dict(front_m=1.5, rear_m=9.25, half_width_m=.7),
                   second=dict(c_m=1.5, l2_m=8., hitch=0., front_m=1.5, rear_m=12., half_width_m=1.25))
        for x, y, straight in ((-19., 0., True), (-9., 10., False)):
            arrays = straight_scene(objects=[(x, y, 0., 0., 2., 1., 0., 0, 7)], v=0., trailer=(.5, 7., 8.))
            arrays["rig"] = rig
            for hitch, expected in ((0., straight), (math.pi / 2, not straight)):
                rig["second"]["hitch"] = hitch
                score = self.SC.check(np.zeros((len(TIMES), 4)), TIMES, arrays)
                self.assertEqual(math.isfinite(score["collide_t"]), expected)

    def test_trailer_settles_on_a_circle(self):
        # base_link on a left circle of radius 30 m at 10 m/s from a straight trailer. Settled, the
        # kingpin K (0.478 m behind base_link) runs on a circle of radius sqrt(30^2 + 0.478^2) and the
        # trailer's axle A, 7.851 m behind K, on the circle where OA is square to AK: the hitch angle
        # is the angle between the tractor and AK, the same at every time. 80 m (10 trailer lengths)
        # is long enough to settle.
        """원 선회에서 트레일러 굴절각 수렴"""
        r, c, l2, v = 30.0, 0.478, 7.851, 10.0
        p = arc(0.0, r, r, v * TIMES)
        cand = np.zeros((1, 16, 4))
        cand[0, :, :2], cand[0, :, 2], cand[0, :, 3] = p, v * TIMES / r, v
        ok = math.hypot(c, r)
        a_k = math.atan2(-r, -c)
        a_a = a_k - math.asin(l2 / ok)
        ax, ay = math.sqrt(ok * ok - l2 * l2) * math.cos(a_a), r + math.sqrt(ok * ok - l2 * l2) * math.sin(a_a)
        settled = -math.atan2(0.0 - ay, -c - ax)
        _, yaw, _ = self.SC.ego_boxes(cand, TIMES, straight_scene(trailer=(c, l2, 13.6)))
        hitch = float(cand[0, -1, 2] - yaw[0, -1, 1])
        print(f"\ntrailer on a 30 m circle: hitch {hitch:.4f} rad at 8 s, settled {settled:.4f} rad")
        self.assertAlmostEqual(hitch, settled, delta=0.002)

    def test_geometry_is_the_simulators_and_the_planners(self):
        # The rig and the amber rule the scorer judges with are those of apps/sim and of the planner.
        """차량 치수와 황색 신호 판단 설정을 시뮬레이터 및 계획기와 대조"""
        root = HERE.parents[1]
        geo = dict(re.findall(r"(\w+)=([-0-9.]+)", re.search(r"struct EgoGeometry \{(.*?)\};", (root / "apps/sim/src/sim.hpp").read_text(encoding="utf-8"), re.S).group(1)))
        self.assertEqual((float(geo["front"]), float(geo["rear_overhang"]), float(geo["width"])),
                         (self.SC.EGO_FRONT_M, self.SC.EGO_REAR_M, self.SC.EGO_WIDTH_M))
        self.assertEqual((float(geo["trailer_front"]), float(geo["trailer_width"])), (self.SC.TRAILER_FRONT_M, self.SC.TRAILER_WIDTH_M))
        city = (root / "apps/sim/src/city/city_sim.cpp").read_text(encoding="utf-8")
        consts = dict(re.findall(r"(ego_\w+)=([-0-9.]+)", city))
        self.assertEqual((float(consts["ego_front"]), float(consts["ego_rear_overhang"]), float(consts["ego_width"])),
                         (self.SC.EGO_FRONT_M, self.SC.EGO_REAR_M, self.SC.EGO_WIDTH_M))
        self.assertEqual((float(consts["ego_trailer_front"]), float(consts["ego_trailer_width"])), (self.SC.TRAILER_FRONT_M, self.SC.TRAILER_WIDTH_M))
        sig = (root / "ros2/src/ets2_autonomy/src/planning/signal_stop.hpp").read_text(encoding="utf-8")
        settings = dict(re.findall(r"(\w+)=([-0-9.]+)", re.search(r"struct SignalStopSettings \{(.*?)\};", sig, re.S).group(1)))
        self.assertEqual((float(settings["amber_decel_mps2"]), float(settings["stop_margin_m"])), (self.SC.AMBER_DECEL_MPS2, self.SC.STOP_MARGIN_M))
        reaction = re.search(r"inline constexpr double stop_reaction_s=([0-9.]+);", (root / "ros2/src/ets2_autonomy/src/control/stop_point.hpp").read_text(encoding="utf-8"))
        self.assertEqual(float(reaction.group(1)), self.SC.STOP_REACTION_S)
        self.assertIn("double reaction_s=stop_reaction_s;", re.search(r"struct SignalStopSettings \{(.*?)\};", sig, re.S).group(1))
        plans = (root / "apps/sim/src/city/signals.cpp").read_text(encoding="utf-8")
        self.assertEqual({float(x) for x in re.findall(r"p\.amber=([0-9.]+)", plans)}, {self.SC.AMBER_S})

    def test_stopped_lead(self):
        # A car (4.6 x 1.9 m) standing with its centre 40 m ahead: its rear at 37.7 m; the ego's bumper
        # (5.2 m ahead of base_link) reaches it when base_link passes 32.5 m. A: 10 t > 32.5 first at
        # 3.5 s. C: 10 t - t^2 / 1.4 > 32.5 first at 5.5 s (32.14 m at 5 s). B stands at 25 m, and
        # 32.5 - x(t) >= 2 + v(t) at every point (27.75 >= 11 at 0.5 s, 7.5 >= 2 standing).
        """정지한 앞차와 충돌하지 않는 후보 선택"""
        arrays = straight_scene(objects=[(40.0, 0.0, 0.0, 0.0, 4.6, 1.9, 0.0, 0, 7)])
        r = self.SC.pick(self.cands, self.logits, TIMES, arrays)
        np.testing.assert_allclose(r["details"]["collide_t"][[0, 2]], [3.5, 5.5])
        self.assertTrue(math.isnan(r["details"]["collide_t"][1]))
        self.assertEqual(r["details"]["headway_short_m"][1], 0.0)
        self.assertEqual(r["index"], 1)

    def test_nothing_to_say_keeps_the_top_mode(self):
        # The lead drives off at 10 m/s (the gap stays 32.5 m, need 12 m); a standing car in the next
        # lane (3.7 m left: 3.7 > 1.25 + 0.95) is not in the way: A, the top mode, is kept.
        """추가 판단 근거가 없을 때 최상위 후보 유지"""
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
        """Flow 궤적과 점수의 ONNX 변환 전후 일치"""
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
        """Flow 단일 입력의 CPU 판단 지연 확인"""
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
        """Flow2가 두 갈래 궤적을 모두 재현하는지 확인"""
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
        """정차한 앞차에 맞춰 궤적 후보의 종점 조절"""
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
        """Flow2 배치 크기별 ONNX와 PyTorch 출력 일치"""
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
        """Flow2 단일 입력의 CPU 판단 지연 확인"""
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
