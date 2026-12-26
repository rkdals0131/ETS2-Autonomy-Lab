"""Recording-time separation and coordinate invariants of traffic forecasting.

검증 수준: 구성요소 시험  [interaction](traj/interaction.py) [v3](traj/v3.py) [v3_obs](traj/v3_obs.py) [v3_driver](traj/v3_driver.py) [v3_train](traj/v3_train.py) [v3_stage4_eval](traj/v3_stage4_eval.py) [양보 감독](traj/v3_stage4_train.py) [제어 응답](../sim/python/traj_policy.py) [종단 가치](traj/v3_stage5_data.py)
"""
import math
import unittest

import numpy as np
import torch

from bev.test_agents import straight_sample
from mppi.dynamics import Config
from traj import interaction_data as data
from traj.interaction import TrafficNet
from traj.plan_response import PlanResponse, plans
from traj.traffic_fit import follow, matched


def crossing():
    scene = straight_sample()
    scene["ego"].update(speed_limit=15., lever=0, steer=0., hitch=0.)
    scene["ego"]["size"]["rear_m"] = 2.3
    scene.update(pose=[0., 0., 0.], stamp_s=3., semaphores=[],
                 lanes=[{"pts": [[0., 0.], [10., 0.], [20., 0.]]}])
    return scene


class InteractionTest(unittest.TestCase):
    def test_v3_lane_lever(self):
        """차로 안의 흔들림과 잠깐의 이탈은 무시하고 실제 인접 차로 진입 방향을 게임 부호로 변환한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj.v3_driver import lane_lever as direction

        def lane_lever(path, corridor, previous=0):
            return int(direction(torch.from_numpy(path)[None], torch.from_numpy(corridor)[None],
                                 torch.tensor([previous]))[0])
        corridor = np.zeros((81, 16))
        corridor[:, 0] = np.arange(81)
        corridor[:, 2] = 1.
        corridor[:, 5] = 3.5
        corridor[:, 8:10] = [3.5, -3.5]
        path = np.zeros((80, 4))
        path[:, 0] = np.arange(80)
        path[:, 1] = np.sin(path[:, 0])
        self.assertEqual(lane_lever(path, corridor), 0)
        path[10:12, 1] = -3.5
        self.assertEqual(lane_lever(path, corridor), 0)
        path[20:, 1] = 3.5
        self.assertEqual(lane_lever(path, corridor), -1)
        path[:, 1] *= -1
        self.assertEqual(lane_lever(path, corridor), 1)
        corridor[:, 9] = 0.
        self.assertEqual(lane_lever(path, corridor), 0)

        path[:, 1] = 2.
        self.assertEqual(lane_lever(path, corridor, -1), -1)
        self.assertEqual(lane_lever(path, corridor, 0), 0)
        path[:, 1] = 3.4
        self.assertEqual(lane_lever(path, corridor, -1), 0)

    def test_braking_lane_request(self):
        """합류 중 감속해도 목표 차로에 계속 진입하면 이미 켠 신호만 유지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj.v3_driver import lane_signals
        corridor = torch.zeros(6, 81, 16)
        corridor[..., 0] = torch.arange(81)
        corridor[..., 2] = 1.
        corridor[..., 5] = 4.5
        corridor[..., 8] = 4.5
        corridor[..., 9] = -4.5
        traj = torch.zeros(6, 80, 4)
        traj[..., 0] = torch.arange(80)
        # 3.14 m is beyond the 2.25 m divider but short of the 3.375 m
        # threshold to signal a new change. The second row mirrors it.
        traj[..., 1] = torch.linspace(0., 3.14, 50).take(torch.arange(80).clamp_max(49))
        traj[1, :, 1] *= -1
        corridor[3, :, 8] = 0.
        traj[4, 42:, 1] = 0.
        previous = torch.tensor([-1., 1., 0., -1., -1., -1.])
        zero = torch.tensor([False]*5+[True])
        lever, _ = lane_signals(traj, corridor, previous, torch.zeros_like(previous), zero, torch.full((6,), 10.))
        self.assertEqual(lever.tolist(), [-1., 1., 0., 0., 0., 0.])

    def test_slow_contact(self):
        """앞차가 1 m/s로 움직이면 같은 속도로 따라갈 수 있고 더 빠르게 접근할 때만 겹친다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from mppi.dynamics import warm_scenes
        from traj.v3 import slow_contact
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["ego"].update(trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        scene["objects"] = [[9.8, 0., 0., 1., 4.27, 1.78, 0., 0, 77]]
        obs, _ = observe(scene)
        batch = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        paths = torch.zeros(1, 2, 80, 6)
        paths[0, :, :, 0] = torch.arange(1, 81)*.1*torch.tensor([[1.], [2.]])
        self.assertEqual(slow_contact(batch, paths).tolist(), [[False, True]])

    def test_v3_followers_and_crossing(self):
        """뒤따르는 저속 차량은 현재 위치에서 검사하고 옆 차로 합류와 횡단은 계속 투영한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from mppi.dynamics import warm_scenes
        from traj.v3 import slow_contact
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["ego"].update(v=0., trailer=dict(c_m=.513, l2_m=7.937, length_m=13.6), hitch=0.)
        paths = torch.zeros(1, 2, 80, 6)
        paths[0, 1, :, 0] = -torch.arange(1, 81)*.1

        def contact(x, y, angle):
            scene["objects"] = [[x, y, angle, 1.98, 4.27, 1.78, 0., 0, 77]]
            obs, _ = observe(scene)
            return slow_contact({k: torch.from_numpy(v)[None] for k, v in obs.items()}, paths)[0].tolist()

        self.assertEqual(contact(-17.54, .4, 0.), [False, True])
        self.assertTrue(contact(-17.54, 4., -.35)[0])
        self.assertTrue(contact(1., 6., -math.pi/2)[0])

    def test_bending_follower(self):
        """회전 중 감속하는 뒤차와 측면 진입·정면 접근·추월·정차 차량을 구분한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)"""
        from mppi.dynamics import warm_scenes
        from traj.v3 import slow_contact
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["ego"].update(v=0., hitch=.097, trailer=dict(c_m=-.013, l2_m=7.919, length_m=13.6))
        paths = torch.zeros(1, 1, 80, 6)
        paths[..., 4] = .097

        def hit(x, y, yaw, speed, accel=0., length=4.78, width=1.83):
            scene["objects"] = [[x, y, yaw, speed, length, width, accel, 0, 77]]
            o, _ = observe(scene)
            return slow_contact({k: torch.from_numpy(v)[None] for k, v in o.items()}, paths).item()

        self.assertFalse(hit(-19.94, 2.8, -.137, 1.61, -1.39, 8.93, 2.56))
        self.assertTrue(hit(-19.94, 2.8, -.137, 1.61, 0., 8.93, 2.56))
        self.assertFalse(hit(-17.06, 1.83, -.325, 1.51, -1.))
        self.assertTrue(hit(-17.06, 1.83, -.325, 1.51))
        self.assertTrue(hit(1., 6., -math.pi/2, 1.8))
        self.assertTrue(hit(10., 0., math.pi, 1.5))
        self.assertTrue(hit(5., 0., 0., 0.))
        self.assertTrue(hit(-18., 4., -.32, 14.))
        self.assertFalse(hit(-18., 5., 0., 14.))
        # A distant vehicle on a bend crosses the tail only after ~8 s
        # of straight extrapolation (B2 Kassel). It is not an imminent cut-in.
        self.assertFalse(hit(-105.38, 3.32, -.05, 11.23, 0., 6.68, 2.1))

    def test_vehicle_beside_cab(self):
        """운전석 옆을 지나 앞으로 비스듬히 들어오는 차를 두고 출발하는 후보만 접촉으로 본다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)"""
        from mppi.dynamics import warm_scenes
        from traj.v3 import slow_contact
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["ego"].update(v=0., trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        # 1초 뒤 차 중심은 (6.84, 2.06)이다. 멈춘 트럭의 앞머리 옆에서는 0.4 m 떨어지고,
        # 3 m 나간 트럭의 앞머리 옆에서는 0.3 m 겹친다.
        scene["objects"] = [[2., 3.3, -.25, 5., 4.22, 1.8, 0., 0, 77]]
        paths = torch.zeros(1, 2, 80, 6)
        paths[0, 1, :, 0] = torch.arange(1, 81)*.3
        o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
        self.assertEqual(slow_contact(o, paths)[0].tolist(), [False, True])

    def test_v3_stopped_vehicle(self):
        """5단 공회전 중 앞차와 겹치는 후보만 차단하고 빈 경로의 목적지에서도 정지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from pathlib import Path
        from mppi.dynamics import warm_scenes
        from traj.v3_driver import V3Driver
        from traj.v3_obs import observe
        checkpoint = Path(__file__).parent / "runs/v3-stage5/v3/r0_s5/best.pt"
        if not checkpoint.is_file() or not torch.cuda.is_available():
            self.skipTest("Stage 5A 모델과 CUDA 필요")
        driver = V3Driver(checkpoint, hybrid=True)
        driver.warm()
        scene = warm_scenes()[0]
        scene["ego"].update(v=5.3/3.6, trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        beside = [8., -4.6, 0., 0., 12.1, 2.7, 0., 1, 66]
        partial = False
        for x in (12.77, 9.8, 8.31, 7.30):
            driver.reset_episode(0)
            scene["objects"] = [[x, -.2, 0., 0., 4.27, 1.78, 0., 0, 77], beside]
            answer = driver.solve(scene)
            gap = x-4.658-4.27/2
            paths = driver.diagnostics(observe(scene)[0])["paths"][0].cpu().numpy()
            crosses = (paths[..., 0] > gap) & (abs(paths[..., 1]+.2) < .8)
            self.assertTrue(crosses.any())
            self.assertFalse(np.any(crosses.any(1) & (np.array(driver.last["scores"]) > 0)))
            self.assertLess(max(p[1] for p in answer["traj"]), gap)
            self.assertLess(answer["controls"]["accel"][0], 0.)
            self.assertEqual(answer["traj"][-1][-1], 0.)
            self.assertIn("77", driver.last["relevant_ids"])
            # 최종 안전 항이 0인 후보를 선택 여부와 관계없이 구분한다.
            masks = driver.last["choice_terms"]["zero_mask"]
            self.assertEqual(masks, [sum(1 << i for i, h in enumerate(row[:4]) if h == 0)
                                     for row in driver.heads])
            self.assertTrue(all(mask & 1 for mask, hit in zip(masks, crosses.any(1)) if hit))
            partial |= any(masks) and not all(masks)
        self.assertTrue(partial)
        self.assertTrue(all(masks))
        self.assertTrue(driver.last["choice_terms"]["all_zero"])
        self.assertEqual(driver.last["choice"], -1)
        scene["objects"] = [beside]
        driver.reset_episode(0)
        # The request leaves the previous one, zero here, at a limited rate.
        self.assertGreater(driver.solve(scene)["controls"]["accel"][9], 0.)
        self.assertTrue(all(driver.last["scores"]))
        # 세 시점에 각각 감속한 뒤차를 동시에 두어도 전 후보가 탈락하지 않는다.
        driver.reset_episode(0)
        scene["ego"].update(v=3.99/3.6, trailer=dict(c_m=.513, l2_m=7.937, length_m=13.6), hitch=0.)
        scene["objects"] = [[x, y, 0., v, 4.27, 1.78, 0., 0, i]
                            for i, (x, y, v) in enumerate(((-17.54, .40, 1.979), (-23.78, .22, 1.938),
                                                          (-29.91, .08, 1.940)), 1)]
        answer = driver.solve(scene)
        self.assertFalse(driver.last["choice_terms"]["all_zero"])
        self.assertFalse(any(m & 1 for m in driver.last["choice_terms"]["zero_mask"]))
        self.assertGreater(answer["controls"]["accel"][0], -4.)
        scene["ego"]["trailer"] = None
        scene.update(lanes=[], route=[], objects=[], goal={"d_m": 5.6})
        for v in (5.3/3.6, 0.):
            driver.reset_episode(0)
            scene["ego"]["v"] = v
            answer = driver.solve(scene)
            self.assertEqual(answer["lever"], 0)
            self.assertLess(answer["controls"]["accel"][0], 0.)
            self.assertLessEqual(max(answer["controls"]["accel"]), 0.)
            self.assertEqual(answer["traj"][-1][-1], 0.)
            # No farther than braking at 1 m/s^2.
            self.assertLess(max(p[1] for p in answer["traj"]), v**2/2+.01)

    def test_v3_blinker_state(self):
        """차량 정렬 후에도 좌회전, 우회전, 꺼짐, 미관측을 ID별로 구분한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from mppi.dynamics import warm_scenes
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["objects"] = [[30 - i*4, 0, 0, 5, 4.5, 1.9, 0, 0, i] for i in (1, 2, 3, 4)]
        scene["blinker_state"] = {"1": 1, "2": 2, "3": 0}
        obs, ids = observe(scene)
        for key, channel in {"1": 2, "2": 3, "3": 1, "4": 0}.items():
            np.testing.assert_array_equal(obs["agent_attr"][ids.index(key), 8:], np.eye(4)[channel])

    def test_v3_game_scene(self):
        """실게임의 빈 연결부와 정지·후진·시간 단절 입력에서도 같은 단독 트랙터 제어열을 반환한다.
        [실게임 장면](../../ros2/src/ets2_autonomy/src/planning/neural_scene.hpp)
        [제어열 형식](../../ros2/src/ets2_autonomy/src/control/neural_drive.hpp)
        """
        import json
        from pathlib import Path
        from mppi.dynamics import warm_scenes
        from traj.v3_driver import V3Driver
        from traj.v3_obs import observe
        checkpoint = Path(__file__).parent / "runs/v3-stage5/v3/r0_s5/best.pt"
        if not checkpoint.is_file() or not torch.cuda.is_available():
            self.skipTest("Stage 5A 모델과 CUDA 필요")
        driver = V3Driver(checkpoint)
        driver.warm()
        scene = next(s for s in warm_scenes() if "near" in s)
        empty = dict(c_m=0., l2_m=0., length_m=0.)
        scene["ego"]["trailer"] = None
        solo, _ = observe(scene)
        expected = driver.solve(scene)
        driver.reset_episode(0)
        scene["ego"]["trailer"] = empty
        actual, _ = observe(scene)
        np.testing.assert_array_equal(actual["rig_bodies"], solo["rig_bodies"])
        self.assertEqual(driver.solve(scene), expected)
        single = dict(c_m=.48, l2_m=7.85, length_m=13.6)
        scene["ego"]["trailer"] = dict(single, second=empty)
        rig = observe(scene)[0]["rig_bodies"]
        scene["ego"]["trailer"] = single
        np.testing.assert_array_equal(rig, observe(scene)[0]["rig_bodies"])

        for t, speed in [(10., 0.), (9., -.3), (9., 0.), (20., -.3)]:
            frame = dict(scene, t=t, route=[], lanes=[], ego=dict(scene["ego"], trailer=empty, v=speed))
            answer = driver.solve(frame)
            # 시간 단절 뒤 실제 신경망에 들어간 관측에는 현재 차체만 유효하다.
            self.assertEqual(driver.obs["ego_hist"][0, :, -1].sum().item(), 1)
            self.assertEqual(driver.obs["prev_valid"].sum().item(), 0)
            json.dumps(answer, allow_nan=False)
            self.assertIs(type(answer["lever"]), int)
            self.assertIn(answer["lever"], (-1, 0, 1))
            controls = answer["controls"]
            self.assertEqual(controls["dt"], .1)
            self.assertEqual(len(controls["steer"]), 81)
            self.assertEqual(len(controls["accel"]), 80)
            driver.reset_episode(0)
            self.assertEqual(driver.solve(frame), answer)

    @torch.no_grad()
    def test_value_ignores_short_term_physics(self):
        """[종단 가치](traj/v3.py)는 장면과 궤적이 같으면 직전 계획과의 차이에 영향을 받지 않는다."""
        from traj.v3 import V3, terminal_features
        from traj.v3_obs import observe
        from mppi.dynamics import warm_scenes
        obs, _ = observe(warm_scenes()[0])
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        net = V3().eval()
        enc = net.encoder(o)
        _, paths, controls, _ = net.proposal(o, enc)
        terminal = terminal_features(o, paths)
        # 초기 가중치가 0이면 입력을 잘못 연결해도 결과가 항상 같다.
        head = net.scorer.value_head
        head[0].weight.fill_(.003)
        head[-1].weight.fill_(.02)
        f = torch.zeros(1, paths.size(1), 18)

        def value():
            return net.scorer(paths, controls[..., 1], enc, f, terminal=terminal)[0][..., 8]

        original = value()
        f[..., 14] = 8.
        torch.testing.assert_close(value(), original, rtol=0, atol=0)
        terminal[..., 0] += 1.
        self.assertTrue((value() > original).all())

    def test_value_pair_order(self):
        """[가치 학습](traj/v3_stage5_train.py)에서 수익이 높은 쪽을 올리고 차이가 작은 쌍은 순위 학습에서 제외한다."""
        from traj.v3_stage5_train import ranking_loss
        z = torch.zeros(3, 2, requires_grad=True)
        ranking_loss(z, torch.tensor([[.8, .2], [.2, .8], [.5, .55]])).backward()
        torch.testing.assert_close(z.grad.sign(), torch.tensor([[-1., 1.], [1., -1.], [0., 0.]]))

    def test_value_launch_choice(self):
        """[출발 평가](traj/v3_stage5_eval.py)에서 출발할 후보가 있어도 정지 후보를 고르면 출발로 세지 않는다."""
        from traj.v3_stage5_eval import launch_choice
        ref = torch.zeros(1, 291, 16)
        ref[..., 0] = ref[..., 4] = torch.arange(291)
        ref[..., 2] = 1.
        paths = torch.zeros(1, 2, 80, 4)
        paths[0, 1, -1] = torch.tensor([12., 0., 0., 4.])
        safe = torch.tensor([True, True])
        stop = launch_choice(ref, dict(paths=paths, choice=0), safe)
        self.assertTrue(stop["safe_available"])
        self.assertFalse(stop["selected"] or stop["safe_selected"])
        go = dict(paths=paths, choice=1)
        self.assertTrue(launch_choice(ref, go, safe)["safe_selected"])
        safe[1] = False
        risky = launch_choice(ref, go, safe)
        self.assertTrue(risky["selected"])
        self.assertFalse(risky["safe_available"] or risky["safe_selected"])

    def test_v3_value_lane_pair(self):
        """옆 차로가 8초 끝점에서 목적지와 연결되는 후보만 비교한다.
        [분기 수집](traj/v3_stage5_branches.py)
        """
        from types import SimpleNamespace
        from traj.v3_stage5_branches import lane_pair
        s = np.arange(101)
        st = SimpleNamespace(width=np.full(101, 4.), left=np.full(101, 4.), left_on=s >= 40,
                             right=np.full(101, np.nan), right_on=np.zeros(101, bool))
        w = SimpleNamespace(st=st, pf=SimpleNamespace(s=s), end=100.)
        # 첫 후보는 왼쪽에 있지만 그 시점의 옆 차로는 목적지로 연결되지 않는다.
        pair = lane_pair(w, s >= 90, np.array([20., 45., 44., 75.]), np.array([4., 4., 0., 0.]),
                         np.ones(4, bool), np.array([1., .8, .5, .9]))
        self.assertEqual(pair, [1, 2])

    def test_gps_finish_bumper(self):
        """차량별 앞범퍼가 10 m 안에 있고 진행률이 99%를 넘을 때만 완주로 센다.
        [단위 시험](../../docs/requirements.md#req-ets-traffic) [GPS 평가](../sim/python/closed_loop.py)
        """
        from traj.branching import loop

        trace = np.zeros((1, 7))
        route = dict(progress_m=995, remaining_m=5)
        self.assertFalse(loop.gps_finish(trace, (15., 0.), route, {"front_m": 4.658}))
        self.assertAlmostEqual(route["front_goal_m"], 10.34)
        self.assertTrue(loop.gps_finish(trace, (15., 0.), route, {"front_m": 5.18}))
        self.assertFalse(loop.gps_finish(trace, (15., 0.), route, {"front_m": 5.}))
        self.assertTrue(loop.gps_finish(trace, (15., 0.), route))  # 치수가 없는 과거 기록
        self.assertFalse(loop.gps_finish(trace, (5., 0.), dict(progress_m=99, remaining_m=1)))

    def test_v3_value_after_plan(self):
        """8초 이후 빨간불 대기와 출발 실패를 구별하고 관측 구간의 신호 위반만 반영한다."""
        from traj.branching import Outcome
        result = Outcome.__new__(Outcome)
        result.t = np.arange(401)/10
        result.end, result.reason = 40., "timeout"
        result.emergency, result.brakes, result.violations = [], [], [7.9, 38.1]
        result.dist = np.zeros(401)
        result.progress, result.possible = np.zeros(400), np.ones(400)
        result.closed = np.zeros(401, bool)
        result.wait = result.stopped = np.ones(401, bool)
        red, reason = result.post(0.)
        self.assertAlmostEqual(red, .15)
        self.assertEqual(reason, "waiting")
        result.wait[:] = False
        self.assertLessEqual(result.post(0.)[0], .15)
        result.dist = result.t*5
        result.progress[:] = .5
        green, reason = result.post(0.)
        self.assertEqual(reason, "driving")
        self.assertGreater(green, red)
        self.assertAlmostEqual(green, .55)
        result.violations = [8.]
        self.assertEqual(result.post(0.)[0], 0.)

    def test_v3_terminal_lane_connection(self):
        """[경로 진행률](../../docs/requirements.md#req-ets-progress) 구성요소 시험

        후보가 도달한 차로별로 전방 40 m 중 목적지로 이어지는 거리를 구분한다.
        """
        from traj.v3 import terminal_features
        ref = torch.zeros(1, 291, 16)
        ref[..., 0] = ref[..., 4] = torch.arange(291)
        ref[..., 2] = 1.
        ref[..., 5] = ref[..., 8] = 4.
        ref[..., 9] = -4.
        ref[:, :31, 10] = ref[:, :51, 11] = ref[:, :41, 12] = 1.
        paths = torch.zeros(1, 3, 80, 4)
        paths[..., -1, 0] = 20.
        paths[..., -1, 1] = torch.tensor([0., 4., -4.])
        o = dict(corridor=ref, corridor_meta=torch.tensor([[60., 0., 300.]]))
        torch.testing.assert_close(terminal_features(o, paths)[..., 3], torch.tensor([[.25, .75, .5]]))

    def test_v3_terminal_road_features(self):
        """정지선 속도와 합법적인 옆 차로 및 목적지로 이어지는 전방 구간을 반영한다."""
        from traj.v3 import terminal_features
        ref = torch.zeros(1,291,16)
        ref[0,:,0] = ref[0,:,4] = torch.arange(291)
        ref[...,2] = 1.
        ref[...,5] = ref[...,8] = 4.
        ref[...,11] = 1.
        ref[:,:61,10] = 1.
        ref[:,20:,13] = 10.
        paths = torch.zeros(1,2,80,4)
        paths[0,:,-1,0] = torch.tensor([10.,70.])
        paths[0,1,-1,1] = 4.
        paths[0,1,-1,3] = 5.
        def features(end, goal):
            return terminal_features(dict(corridor=ref, corridor_meta=torch.tensor([[end, 0., goal]])), paths)
        torch.testing.assert_close(features(110., 300.), torch.tensor([[[1.,0.,1.,.5],[.5,.5,1.,1.]]]))
        ref[...,10] = 1.
        paths[0,1,-1,3] = 25.
        self.assertEqual(features(110., 120.)[0,1,1], 0.)
        self.assertEqual(features(110., 300.)[0,1,3], 1.)
        paths[0,1,-1,0] = 210.
        torch.testing.assert_close(features(220., 300.)[0,1], torch.tensor([1.5,0.,1.,1.]))
        self.assertEqual(features(210., 300.)[0,1,3], 0.)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA 필요")
    @torch.inference_mode()
    def test_v3_terminal_weight_and_bridge(self):
        """종단 가치의 가중치만 바꿔도 브리지가 읽는 궤적과 제어 명령 형식을 유지한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory) [공용 점수](traj/scorer.py)
        """
        import json
        from pathlib import Path
        from apps.sim.python.traj_policy import Policy
        from mppi.dynamics import warm_scenes
        from traj.v3_obs import observe
        from traj.v3_teacher import total_score
        checkpoint = Path(__file__).parent/"runs/v3-stage4-b/v3/r0_s4/best.pt"
        if not checkpoint.is_file():
            self.skipTest("Stage 4B 모델 필요")
        scene = next(x for x in warm_scenes() if x["objects"])
        obs, _ = observe(scene)
        for weight in (0., 2.):
            policy = Policy(v3=checkpoint, v3_value_weight=weight)
            driver = policy.planner
            out = driver.diagnostics(obs)
            h = out["heads"]
            expected = total_score(h[..., :4], h[..., 4:8], h[..., 8], weight)
            torch.testing.assert_close(out["scores"], expected, rtol=0, atol=1e-6)
            if weight == 0:
                self.assertEqual(driver.net.scorer.value_weight.item(), 0.)
                self.assertTrue((h[..., 8] == .5).all())
                tensors = {k: torch.from_numpy(v)[None].cuda() for k,v in obs.items()}
                legacy, scores = driver.net.scorer(out["paths"], out["controls"][..., 1],
                                                    driver.net.encoder(tensors), out["features"], value_weight=0.)
                torch.testing.assert_close(h[..., :8], legacy[..., :8], rtol=0, atol=1e-6)
                torch.testing.assert_close(out["scores"], scores, rtol=0, atol=1e-6)
                previous = checkpoint.parents[3]/"v3-stage5/before.pt"
                if previous.exists():
                    ref = torch.load(previous, map_location="cpu", weights_only=True)[2, True]
                    for key in ("scores", "choice", "traj", "controls"):
                        torch.testing.assert_close(out[key].cpu(), ref[key], rtol=0, atol=1e-6)
                    torch.testing.assert_close(h[..., :8].cpu(), ref["heads"][..., :8], rtol=0, atol=1e-6)
                original = h
            else:
                torch.testing.assert_close(h, original, rtol=0, atol=1e-6)
                self.assertFalse(torch.equal(expected, total_score(h[..., :4], h[..., 4:8])))
            msg = json.loads(json.dumps(policy(scene), allow_nan=False))
            self.assertEqual(msg["branch"], "v3-raw")
            path, u = np.array(msg["traj"]), msg["controls"]
            self.assertTrue(path.shape[1] == 5 and (np.diff(path[:, 0]) > 0).all())
            self.assertGreater(u["dt"], 0)
            self.assertGreater(len(u["accel"]), 0)
            self.assertEqual(len(u["steer"]), len(u["accel"])+1)
            self.assertAlmostEqual(len(u["accel"])*u["dt"], path[-1, 0])

    def test_v3_stage4_noncol_metrics(self):
        """충돌 후 감속은 제외하고 충돌 없이 근접한 경우는 평가에 포함 [단위 시험](../../docs/requirements.md#req-ets-traffic)"""
        from traj.v3_stage4_eval import noncol_metrics
        result = noncol_metrics(np.array([0., 2., 0.]), np.array([0., 2., 9.]),
                                np.array([.9, .4, 1.]), np.array([1., .5, 0.]), np.array([1., .2, 0.]))
        self.assertEqual(result["noncol_n"], 2)
        self.assertAlmostEqual(result["noncol_induced_r"], 1.)
        self.assertAlmostEqual(result["noncol_courtesy_mae"], .1)
        self.assertAlmostEqual(result["noncol_courtesy_brier"], .01)
        self.assertEqual(result["noncol_low_auc"], 1.)

    def test_v3_stage4_pre_contact_and_courtesy_bce(self):
        """접촉 후 감속 배제와 포화된 양보 로짓의 감독 [단위 시험](../../docs/requirements.md#req-ets-traffic)"""
        from traj import v3_stage4_train as cf
        valid = np.ones((1, 3, 31, 16), bool)
        x = dict(agents=np.zeros((1, 32, 5, 11), np.float32), wm_valid=valid, null_valid=valid[:, 0],
                 wm_a=np.zeros(valid.shape, np.float32), null_a=np.zeros(valid[:, 0].shape, np.float32),
                 collision=np.array([[True, True, False]]), present=np.ones((1, 3), bool))
        x["agents"][0, 1, -1, 0] = 121.
        x["wm_a"][:, :, 1] = -10.
        x["wm_a"][:, :, 0, 1:3] = [-2., -9.]
        pre, induced, court = cf.clean_response(x, np.array([[1., .4, -1.]]))
        np.testing.assert_array_equal(induced, [[2., 0., 9.]])
        np.testing.assert_array_equal(court, [[.5, 1., 0.]])
        x.update(pre_col=pre, induced_decel=induced, wm_v=np.zeros_like(x["wm_a"]),
                 null_v=np.zeros_like(x["null_a"]), wm_truth=np.zeros((*valid.shape, 2), np.float32),
                 null_truth=np.zeros((*valid[:, 0].shape, 2), np.float32))
        batch = {k: torch.from_numpy(v) for k, v in x.items()}
        acc = torch.zeros(1, 4, 31, 16)
        acc[:, :-1] = -.5
        acc.requires_grad_()
        losses = cf.cf_world_loss(batch, torch.zeros(1, 4, 31, 3, 16, 6), torch.zeros(1, 4, 31, 3),
                                  torch.zeros(1, 4, 31, 16, 2), torch.zeros(1, 3), acc*0, acc)
        losses[-1].backward()
        self.assertNotEqual(acc.grad[0, 0, 0, 1], 0.)
        self.assertEqual(acc.grad[0, 0, 0, 2], 0.)
        self.assertNotEqual(acc.grad[0, 2, 0, 2], 0.)
        logits = torch.full((1, 3, 9), 7.65, requires_grad=True)
        batch["labels"] = torch.zeros_like(logits)
        heads = logits.sigmoid()
        scores = cf.total_score(heads[..., :4], heads[..., 4:8])
        cf.cf_scorer_loss(batch, heads, scores)[0].backward()
        self.assertTrue(logits.grad.isfinite().all())
        self.assertEqual(logits.grad[0, :2, 6].abs().sum(), 0.)
        self.assertGreater(logits.grad[0, 2, 6], 1.)

    def test_v3_stage4_cf_losses_and_masking(self):
        """반사실 감속 및 양보 감독의 적용 범위와 역전파 [통합 시험](../../docs/requirements.md#req-ets-traffic)"""
        from mppi.dynamics import warm_scenes
        from traj import v3_stage4_train as cf
        from traj.v3 import V3
        from traj.v3_obs import observe
        safety = np.ones((1, 6, 4), np.float32)
        safety[0, 4:, 0] = 0.
        y = cf.cf_labels(dict(min_sep=np.array([[-1., -1., 0., 1., 3., 3.]]),
                              collision=np.array([[False, True, False, False, False, False]]),
                              teacher_safety=safety,
                              teacher_quality=np.ones((1, 6, 4), np.float32)),
                         np.array([[1., 0., .4, .5, 0., 1.]]))
        np.testing.assert_allclose(y[0, :, 0], [1., 0., .2, .6, .2, 1.])
        self.assertEqual(y[0, 1, 8], 0.)
        heads = torch.full((2, 6, 9), .5, requires_grad=True)
        cf.s3.hydra(heads, torch.from_numpy(y).expand_as(heads), torch.ones(2, 6, dtype=torch.bool),
                    torch.tensor([True, False])).backward()
        self.assertEqual(heads.grad[0, :, 6].abs().sum(), 0.)
        self.assertGreater(heads.grad[1, :, 6].abs().sum(), 0.)
        scene = warm_scenes()[0]
        scene["objects"] = [[20, 0, 0, 0, 4, 2, 0, 0, 1], [0, 4, 0, 8, 4, 2, 0, 0, 2]]
        o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
        net = V3()
        net.scorer.courtesy_active.fill_(True)
        _, paths, controls, _ = net.proposal(o, net.encoder(o))
        valid = torch.zeros(1, 6, 31, 16, dtype=torch.bool)
        valid[:, :, :2] = True
        truth = torch.zeros(1, 6, 31, 16, 2)
        truth[:, 1, 0, :, 0] = 4.
        x = dict(o, labels=torch.from_numpy(y), present=torch.ones(1, 6, dtype=torch.bool),
                 paths=paths[:, :6, :, :4].detach(), request=controls[:, :6, :, 1].detach(),
                 short=paths[:, :6, 4::5].detach(), static=torch.zeros(1, 6, 11),
                 wm_condition=paths[:, :6, 4::5, :4].detach(), wm_truth=truth, wm_valid=valid,
                 null_truth=truth[:, 0], null_valid=valid[:, 0], induced_decel=torch.arange(6.)[None])
        x.update(wm_v=valid.float()*3., null_v=valid[:, 0].float()*5.,
                 collision=x["labels"][..., 0] == 0, pre_col=torch.ones(1, 6, 16, dtype=torch.bool),
                 wm_a=-valid.float(), null_a=torch.zeros_like(valid[:, 0], dtype=torch.float))
        out = cf.cf_forward(net, x)
        out[0].retain_grad()
        out[6].retain_grad()
        # Cached controls are fixed. Proposal receives its own trajectory supervision.
        wm = cf.cf_world_loss(x, *out[:6])
        self.assertTrue((wm[-2:] > 0).all())
        aux = cf.cf_scorer_loss(x, *out[6:]).sum()
        self.assertIsNone(torch.autograd.grad(aux, next(net.encoder.parameters()), allow_unused=True,
                                              retain_graph=True)[0])
        loss = wm.sum()+aux
        (loss+controls.square().mean()+paths[..., 3].mean()).backward()
        self.assertEqual(out[0].grad[..., 4:].abs().sum(), 0.)
        self.assertGreater(out[6].grad[..., 6].abs().sum(), 0.)
        for name, module in net.named_children():
            grads = torch.cat([p.grad.flatten() for p in module.parameters() if p.requires_grad])
            self.assertTrue(grads.isfinite().all(), name)
            self.assertGreater(grads.norm(), 0., name)

    def test_v3_courtesy_active_backward_compat(self):
        """교통 양보 점수의 호환성과 공동 역전파 [통합 시험](../../docs/requirements.md#req-ets-traffic)"""
        from pathlib import Path
        from mppi.dynamics import warm_scenes
        from traj.v3 import V3, load_stage12_r0
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["objects"] = [[25, 0, 0, 0, 4, 2, 0, 0, 7], [0, 4, 0, 9, 4, 2, 0, 0, 8]]
        o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
        net = V3().eval()
        path = Path(__file__).parent/"runs/v3-stage3-v3/r1_s3/best.pt"
        if path.exists():
            legacy = torch.load(path, map_location="cpu", weights_only=True)["model"]
        else:
            legacy = net.state_dict()
            del legacy["scorer.courtesy_active"]
            del legacy["scorer.court_gain"]
        net.scorer.courtesy_active.fill_(True)
        load_stage12_r0(net, {"model": legacy})
        self.assertFalse(net.scorer.courtesy_active)
        self.assertEqual(net.scorer.court_gain.item(), 0.)
        with torch.no_grad():
            result = net(o)
            self.assertEqual(result["active"].sum().item(), 2)
            enc = net.encoder(o)
            features = result["features"].clone()
            def rescore(decel):
                features[..., 4] = decel
                from traj.v3 import terminal_features
                return net.scorer(result["paths"], result["controls"][..., 1], enc, features,
                                  terminal=terminal_features(o, result["paths"]))
            for decel in (0., 3.):
                heads, scores = rescore(decel)
                self.assertTrue(torch.equal(heads, result["heads"]) and torch.equal(scores, result["scores"]))
                self.assertTrue((heads[..., 6] == 1.).all())
            net.scorer.courtesy_active.fill_(True)
            net.scorer.court_gain.fill_(3.)
            self.assertTrue((rescore(0.)[0][..., 6] > rescore(3.5)[0][..., 6]).all())
            empty = {k: torch.from_numpy(v)[None] for k, v in observe(warm_scenes()[0])[0].items()}
            self.assertTrue((net(empty)["heads"][..., 6] == 1.).all())
            # Isolate the physical term at zero residual logit. A saturated
            # legacy sigmoid has no fixed probability drop for a fixed logit shift.
            for head in (net.scorer.phys_head, net.scorer.scene_head):
                head[-1].weight[6].zero_()
                head[-1].bias[6].zero_()
            court = torch.stack([rescore(d)[0][..., 6] for d in (0., 1., 2., 3., 3.5)])
            self.assertTrue((court.diff(dim=0) <= 0).all())
            self.assertTrue((court[0]-court[-1] >= .25).all())
        # World receives forecast supervision separately from the detached interaction features.
        out = net(o)
        loss = out["heads"][..., 6].mean() + out["future"].square().mean() + out["logits"].square().mean()
        loss.backward()
        for name, p in net.named_parameters():
            if p.requires_grad:
                self.assertIsNotNone(p.grad, name)
                self.assertTrue(p.grad.isfinite().all(), name)
        for module in (net.encoder, net.world, net.proposal, net.scorer):
            self.assertTrue(any(p.grad.abs().sum() > 0 for p in module.parameters() if p.requires_grad))

    def test_v3_stage4_collect_guards_and_pack(self):
        """반사실 자료 분리와 차량 추적 및 감사 하한 [단위 시험](../../docs/requirements.md#req-ets-traffic)
        [경로 분할](traj/splits.py) [기존 분기 자료](traj/v3_stage4_collect.py)"""
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from traj import splits, v3_stage4_collect as cf
        for strip in ("s56-lyon", "s57-reims", "s63-stuttgart", "s68-hamburg", "s68-leipzig", "game-13"):
            with self.assertRaises(ValueError):
                cf.reject_locked(strip)
            with self.assertRaises(ValueError):
                cf.check_split("train", strip)
        frames = [[[i, t+i, 0, 0, 0, 0, 0] for i in ids]
                  for t, ids in enumerate([[1, 2], [2, 1], [2]]+[[]]*13)]
        states, valid = cf.tracks({"frames": frames}, {"1": 0, "2": 1})
        np.testing.assert_array_equal(states[:2, :3, 0], [[1, 2, 0], [2, 3, 4]])
        np.testing.assert_array_equal(valid[:2, :3], [[True, True, False], [True]*3])
        with TemporaryDirectory() as tmp, patch.object(cf, "ROOT", Path(tmp)):
            for role, strip, pairs, collisions in (("dev", splits.DEV[0], 800, 80),
                                                   ("train", splits.TRAIN[0], 5000, 500)):
                row = dict(name="example", strip=strip, args=["--map-name", strip], policy="v3",
                           model="student.pt", style="normal", rig="double", seed=1)
                plan = cf.ROOT/f"{role}.json"
                plan.write_text(json.dumps(dict(runs=[row])))
                with self.assertRaises(ValueError):
                    cf.read_plan(role)
                row["rig"] = "single"
                plan.write_text(json.dumps(dict(runs=[row])))
                folder = cf.ROOT/"cache"/f"{role}_cf"
                folder.mkdir(parents=True)
                for n, hits in ((pairs-1, collisions), (pairs, collisions-1), (pairs, collisions)):
                    hit = np.zeros((n, 2), bool)
                    hit[:hits, 1] = True
                    np.savez(folder/"pairs.npz", strip=strip, ai_style="normal", seed=1, rig="single", policy="v3",
                             present=np.ones_like(hit), collision=hit, courtesy=np.tile([0., 1.], (n, 1)),
                             induced_decel=np.tile([3., 0.], (n, 1)), wm_valid=np.ones((n, 2, 1, 1), bool),
                             wm_truth=np.zeros((n, 2, 1, 1, 2)))
                    self.assertEqual(cf.audit(role), n == pairs and hits == collisions)

    def test_v3_proposal_current_offset(self):
        """현재 횡편차를 기준으로 제안 궤적 생성"""
        from traj.v3 import K, Proposal
        net = Proposal()
        ref = torch.zeros(2, 10, 16)
        ref[:, :, 0] = ref[:, :, 4] = torch.arange(10)
        ref[:, :, 2] = 1.
        ref[1, :, 1] = -2.2
        at = torch.zeros(2, K, 8, 16)
        at[..., 8], at[..., 9] = 4.5, -4.5
        residual = torch.zeros(2, K, 8)
        residual[0] = torch.linspace(-.3, .3, 8)
        lateral, dense = net.lateral_profile(ref, at, residual)
        u = (torch.arange(1, 9)/4).clamp_max(1.)
        old = net.side[:, None]*4.5*u.square()*(3-2*u)+residual[0]
        old_dense = torch.nn.functional.interpolate(torch.nn.functional.pad(old[None], (1, 0)),
                                                    size=81, mode="linear", align_corners=True)
        self.assertTrue(torch.equal(lateral[0], old))
        self.assertTrue(torch.equal(dense[:1], old_dense))
        self.assertAlmostEqual(float(dense[1, 1, 0]), 2.2, places=5)
        self.assertTrue((dense[1, 1].diff() >= -1e-6).all())
        self.assertAlmostEqual(float(dense[1, 1, -1]), 4.5)

    def test_v3_sim_outlier_gradient(self):
        """이상치가 포함된 예측의 기울기 유한성 확인"""
        from traj.v3_stage3_train import sim_wm_loss
        target = torch.zeros(1, 1, 16, 2)
        target[..., 0] = torch.arange(1, 17)
        future = torch.zeros(1, 1, 3, 16, 6)
        future[..., :2] = target[:, :, None]
        future[:, :, 1, 8:, 1] = 9.
        future[:, :, 2, :, 0] += 2.5
        future.requires_grad_()
        loss = sim_wm_loss(future, torch.zeros(1, 1, 3), target, torch.ones(1, 1, 16, dtype=torch.bool))
        loss.backward()
        self.assertTrue(future.grad.isfinite().all())
        self.assertTrue((future.grad[:, :, 1, 8:, 1] > 0).all())
        self.assertFalse(future.grad[:, :, 2].any())
        self.assertFalse(future.grad[..., 4:].any())

    def test_v3_dense_rear_approach(self):
        """밀집 교통에서 후방 접근 차량 보존"""
        from mppi.dynamics import warm_scenes
        from traj.v3 import relevant
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["objects"] = [[80+i*4, 4, 0, 10, 4, 2, 0, 0, i] for i in range(29)]
        scene["objects"] += [[-56, 0, 0, 17, 4, 2, 0, 0, 29],
                             [20, 0, math.pi/2, 0, 4, 2, 0, 0, 30],
                             [65, 0, 0, 2, 4, 2, 0, 0, 31]]
        obs, keys = observe(scene)
        o = {k: torch.from_numpy(v)[None].half() for k, v in obs.items()}
        paths = torch.zeros(1, 2, 80, 6, dtype=torch.float16)
        paths[0, 0, :, 0] = torch.arange(1, 81)
        for p in (paths, paths[:, :, 4::5], None):
            selected = {keys[i] for i in relevant(o, p)[0]}
            self.assertTrue({"29", "30", "31"} <= selected)

    def test_v3_multilane_exit(self):
        """두세 차로 떨어진 출구로 한 차로 접근하면 직진과 반대 이동보다 유리하다.
        [구성요소 시험](../../docs/requirements.md#req-ets-progress)
        [분기 선별](traj/v3_stage5_branches.py) [교사](traj/v3_teacher.py)"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher
        from traj.v3 import physics
        from traj.v3_obs import observe
        from traj.v3_stage5_branches import exit_change, lane_pair

        for delta in (-3, 2, 0):
            scene = warm_scenes()[0]
            if delta:
                scene["exit_need"] = dict(delta=delta, distance_m=160.)
            w = teacher.observe(teacher.CoupledDecoder(), scene)
            obs, _ = observe(scene)
            self.assertEqual(tuple(obs["corridor_meta"][5:]), (delta, 160. if delta else -1.))
            ref = obs["corridor"]
            w.st.left[:] = ref[:, 8] = 3.5
            w.st.right[:] = ref[:, 9] = -3.5
            w.st.width[:] = ref[:, 5] = 3.5
            w.st.own_on[:] = w.st.left_on[:] = w.st.right_on[:] = False
            ref[:, 10:13] = 0
            ref[:, 15] = 10.
            paths = torch.zeros(1, 3, 80, 6)
            paths[..., 0] = torch.arange(1, 81)
            paths[0, :, :, 1] = torch.tensor([[3.5], [0.], [-3.5]]) * (1 if delta <= 0 else -1)
            x, y = paths[0, ..., 0].numpy(), paths[0, ..., 1].numpy()
            expected = [1., .5, 0.] if delta else [1., 1., 1.]
            np.testing.assert_allclose(teacher.route_progress(w, x, y)/80, expected)
            o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
            f = physics(o, paths, torch.zeros_like(paths[..., :2]))
            torch.testing.assert_close(f[0, :, 9], torch.tensor(expected))
            change = exit_change(w)
            self.assertEqual(change.any(), bool(delta))
            if delta:
                self.assertEqual(lane_pair(w, change, x[:, -1], y[:, -1], np.ones(3, bool),
                                           np.array(expected)), [0, 1])

    def test_closed_road_label(self):
        """통행 제한과 막힌 길의 정차는 자유 출발 실패 표적에서 제외한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-progress)"""
        from traj.branching import Outcome, closed_road
        outcome = Outcome.__new__(Outcome)
        outcome.end, outcome.t, outcome.violations = 38., np.arange(0., 38., .1), []
        outcome.reason = "standing"
        outcome.closed = np.zeros_like(outcome.t, bool)
        self.assertEqual(outcome.post(0), (.15, "standing"))
        for reason in ("player_blocked", "road_end"):
            outcome.closed[-1] = closed_road(dict(road_end=dict(reason=reason, distance_m=15)))
            self.assertEqual(outcome.post(0), (None, "blocked_road"))

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA required")
    def test_live_policy_log_replay(self):
        """게임과 녹화 재생의 응답을 각각 압축 로그에 연결해 선택과 점수를 재현한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        [재추론](../sim/python/bag_parity.py) [로그 경로](../../tools/recorded_names.py)"""
        import tempfile
        from pathlib import Path
        from traj.splits import REPO
        from mppi.dynamics import warm_scenes
        from traj_policy import Policy
        from bag_parity import replay_decisions
        model = REPO / "apps/learn/runs/v3-stage5/v3/r0_s5/best.pt"
        with tempfile.TemporaryDirectory() as tmp:
            for hybrid in (False, True):
                folder = Path(tmp)/"neural" if hybrid else Path(tmp)
                log = folder/f"neural-20261218-00000{int(hybrid)}.jsonl.gz"
                log.parent.mkdir(exist_ok=True)
                m = Policy(v3=model, v3_hybrid=hybrid, log=log)
                requested = {}
                try:
                    for i in range(3):
                        scene = dict(warm_scenes()[0], t=.1*i)
                        a = m(scene)
                        m.log_answer(scene)
                        requested[a["policy_step"]] = (a["branch"],a["choice"],a["lever"])
                finally:
                    m.log.close()
                import gzip, json
                with gzip.open(log, "rt", encoding="utf8") as stream:
                    record = json.loads(next(stream))
                self.assertGreater(record["cuda_ms"], 0)
                self.assertEqual(record["wall_infer_ms"], record["infer_ms"])
                self.assertGreaterEqual(record["vram_reserved_mb"], record["vram_alloc_mb"])
                result = replay_decisions({a["policy_log"]: requested}, Path(tmp))
                self.assertEqual(result["matched"], 3)
                self.assertEqual(result["score_max"], 0)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA required")
    def test_city_json_and_memory(self):
        """같은 PlannerCore 장면에서 JSON 단건과 메모리 배치가 관측 이력과 직접 제어를 보존한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        [메모리 전달](../sim/src/city_vec_capi.cpp) [관측](../sim/src/v3_observation.cpp)"""
        from traj.branching import CityVec, read, sample
        from traj.v3_obs import views
        from traj.v3_driver import V3Driver
        from traj.splits import REPO
        root = REPO
        model = root / "apps/learn/runs/v3-stage5/v3/r0_s5/best.pt"
        if not model.exists() or not (root / "apps/sim/build/city_vec.dll").exists():
            self.skipTest("Stage 5A and CityVec required")
        live, batch = V3Driver(model, commands=False), V3Driver(model)
        for row in read(root/"apps/sim/scenarios/stage5_demo.json")["runs"]:
            if row["case"] not in ("open", "stop", "city"):
                continue
            args = row["args"]
            for opt in ("--graph", "--junctions", "--route", "--signals"):
                if opt in args:
                    args[args.index(opt)+1] = str(root / args[args.index(opt)+1])
            live.reset_episode(0)
            with CityVec(1) as pool:
                pool.configure(0, args, hybrid=False)
                for _ in range(12):
                    batch.request(pool)
                    scene = pool.scene(0)
                    self.assertEqual(sample(scene), sample(pool.scene(0, sample=True)))
                    expected = live.solve(scene)
                    batch.enqueue_pool(pool)
                    action = batch.collect()
                    np.testing.assert_array_equal(live.rows, batch.rows)
                    np.testing.assert_array_equal(live.state, batch.state)
                    need = scene.get("exit_need") or {}
                    np.testing.assert_array_equal(views(batch.rows[0])["corridor_meta"][5:],
                                                  np.float32([need.get("delta", 0), need.get("distance_m", -1)]))
                    self.assertEqual(expected, action.answer(scene, 0))
                    action.submit(pool)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA required")
    def test_branch_signalling_matches_live_policy(self):
        """디종 추월의 첫 8초에 배포 응답과 같은 궤적·제어를 분기에 주면 차로 채택도 같다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        [분기](traj/branching.py)"""
        from traj.branching import CityVec, read, submit_branch
        from traj.v3_driver import V3Driver
        from traj.splits import REPO
        root = REPO
        checkpoint = root / "apps/learn/runs/v3-stage5/v3/r0_s5/best.pt"
        if not checkpoint.exists() or not (root / "apps/sim/build/city_vec.dll").exists():
            self.skipTest("Stage 5A and CityVec required")
        row = next(r for r in read(root/"apps/sim/scenarios/stage5_demo.json")["runs"]
                   if r["case"] == "open")
        args = row["args"]
        for opt in ("--graph", "--junctions", "--route"):
            args[args.index(opt)+1] = str(root / args[args.index(opt)+1])
        driver = V3Driver(checkpoint)
        with CityVec(2, threads=2) as pool:
            pool.configure(0, args, hybrid=False)
            pool.step_until_policy(slots=[0])
            pool.snapshot_copy(0, 1)
            signals, changes = [], []
            for _ in range(80):
                pool.step_until_policy(slots=[0])
                driver.pack(pool)
                action = driver.replay(1)
                signals.append(int(action.lever[0]))
                origin = pool.scene(0)
                changes.append(origin["ego"]["lane_change"]["state"])
                action.submit(pool)
                pool.step_until_policy(slots=[1])
                self.assertEqual(origin, pool.scene(1))
                self.assertEqual(pool.state(0), pool.state(1))
                submit_branch(pool, driver, action.traj, action.controls)
                pool.step_until_policy()
                self.assertEqual([(r.lever, r.intent) for r in pool.rows],
                                 [(signals[-1], int(action.intent[0]))]*2)
            self.assertIn(-1, signals)
            self.assertEqual(signals[-1], 0)
            self.assertIn("execute", changes)
            self.assertNotEqual(changes[-1], "execute")

    def test_no_branch_future(self):
        """8초 전에 한 후보가 이탈하면 종단 가치 쌍을 만들지 않는다.
        [분기 결과](traj/v3_stage5_data.py)"""
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from traj import v3_stage5_data as data
        from traj.splits import TRAIN
        name = TRAIN[0]
        row = dict(name="early", strip=name, args=["--map-name", name])
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            branch = root/"branches/train/early-0-0"
            data.save(branch/"metrics.json", {"end_reason": "left_strip", "sim_s": 5.})
            (branch/"post.jsonl").touch()
            self.assertFalse(data.pack_pair("train", dict(row=row, index=0, t=0.), root))

    def test_pair_caps(self):
        """희소한 출발 사례를 합류 후보로 채우지 않고 서로 다른 경로에 먼저 배정한다.
        [선별](traj/v3_stage5_balance.py)"""
        from traj.v3_stage5_balance import select
        rows = [(dict(strip=name), [dict(kind="merge", index=i) for i in range(5)])
                for name in ("a", "b")]
        rows[0][1].append(dict(kind="start", index=7))
        result = select(rows, 2, 57)
        self.assertCountEqual([r["kind"] for r in result], ["merge", "merge", "start"])
        self.assertEqual({r["row"]["strip"] for r in result if r["kind"] == "merge"}, {"a", "b"})

    def test_boundary_between_traffic_samples(self):
        """0.2초의 6 cm 이탈은 0.5초에 회랑으로 복귀해도 검출한다. 충돌용 차체는 유지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        [교사](traj/v3_teacher.py) [차체](traj/v3.py)"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher
        from traj.v3 import physics, boundary_corners
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        scene["ego"].update(trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        scene["route"] = [[0., 0.], [260., 0.]]
        scene["objects"] = []
        obs, _ = observe(scene)
        world = teacher.observe(teacher.CoupledDecoder(), scene)
        world.st.edge_left[:] = obs["corridor"][:, 6] = 1.75
        world.st.edge_right[:] = obs["corridor"][:, 7] = -1.75
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        paths = torch.zeros(1, 2, 80, 6)
        paths[0, 0, 1, 1] = .56
        paths[0, 1, 1, 1] = .54
        corners = boundary_corners(paths, o["rig_bodies"])
        torch.testing.assert_close(corners[0, 0, 0, 0, :, 0], torch.tensor([-1., -1., 5.2, 5.2]))
        self.assertAlmostEqual(float(obs["rig_bodies"][0, 0]+obs["rig_bodies"][0, 4]), 4.658, places=5)
        edge = physics(o, paths, torch.zeros_like(paths[..., :2]))[0, :, 5]
        torch.testing.assert_close(edge, torch.tensor([.06, .04]))
        target = teacher.body_scores(scene, world, paths[0, ..., :4].numpy())[-1]
        np.testing.assert_allclose(target, [.06, .04], atol=1e-5)

    def test_v3_parallel_lane_progress(self):
        """현재 차로와 옆 차로의 진행률 비교
        [단위 시험](../../docs/requirements.md#req-ets-progress)"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher
        from traj.v3 import physics
        from traj.v3_obs import observe
        scene = warm_scenes()[0]
        world = teacher.observe(teacher.CoupledDecoder(), scene)
        obs, _ = observe(scene)
        ref = obs["corridor"]
        world.st.left[:] = ref[:, 8] = 3.5
        world.st.left_on[:] = ref[:, 11] = True
        world.st.width[:] = ref[:, 5] = 3.5
        ref[:, 15] = 10.
        paths = torch.zeros(1, 3, 80, 6)
        paths[..., 0] = torch.arange(1, 81)
        paths[0, :, :, 1] = torch.tensor([[0.], [3.5], [8.]])
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        for own, expected in ((True, [1., .60, 0.]), (False, [0., 1., 0.])):
            world.st.own_on[:] = ref[:, 10] = own
            progress = teacher.route_progress(world, paths[0, ..., 0].numpy(), paths[0, ..., 1].numpy())
            np.testing.assert_allclose(progress/80, expected)
            f = physics(o, paths, torch.zeros_like(paths[..., :2]))
            torch.testing.assert_close(f[0, :, 9], torch.tensor(expected))

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA required")
    @torch.inference_mode()
    def test_v3_driver_dense_graph(self):
        """혼잡 장면에서 CUDA 그래프 반복 실행과 진단 결과 확인"""
        from pathlib import Path
        from mppi.dynamics import warm_scenes
        from traj.v3_driver import V3Driver
        from traj.v3_obs import observe
        checkpoint = Path(__file__).parent/"runs/v3-road-v3/r0/best.pt"
        if not checkpoint.exists():
            self.skipTest("requires local r0")
        driver = V3Driver(checkpoint)
        driver.capture()
        scene = warm_scenes()[0]
        empty, _ = observe(scene)
        scene["objects"] = [[i*6-40, (i%3-1)*3.5, 0, 8, 4, 2, 0, 0, i] for i in range(32)]
        obs, _ = observe(scene)
        obs["corridor"][:, 1] -= 2.2
        replay = driver.diagnostics(obs)
        eager = driver.net({k: torch.from_numpy(v)[None].cuda() for k, v in obs.items()})
        self.assertTrue(replay["active"].all())
        for k in ("knots", "paths", "scores", "heads", "features", "traj", "future", "logits"):
            self.assertTrue(replay[k].isfinite().all())
            torch.testing.assert_close(replay[k], eager[k], atol=1e-4, rtol=0)
        self.assertFalse(driver.diagnostics(empty)["active"].any())

    @torch.no_grad()
    def test_v3_shared_lattice_and_student_scores(self):
        """같은 후보 궤적에 대한 학생 정책 점수 경로 대조"""
        from mppi.dynamics import warm_scenes
        from traj.v3 import V3, physics, terminal_features
        from traj.v3_obs import observe
        obs, _ = observe(warm_scenes()[6])
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        net = V3().eval()
        y = net(o, empty=True)
        ids = [1, 5, 10]
        paths, u = y["paths"][:, ids, :, :4], y["controls"][:, ids]
        f = physics(o, paths, u)
        torch.testing.assert_close(f, y["features"][:, ids])
        heads, scores = net.scorer(paths, u[..., 1], net.encoder(o), f, terminal=terminal_features(o, paths))
        torch.testing.assert_close(heads, y["heads"][:, ids])
        torch.testing.assert_close(scores, y["scores"][:, ids])
        # Unwrapped and wrapped representations of the same physical turn.
        paths = paths.clone()
        paths[..., 2] = torch.arange(80)*.05
        wrapped = paths.clone()
        wrapped[..., 2] = torch.atan2(paths[..., 2].sin(), paths[..., 2].cos())
        torch.testing.assert_close(physics(o, paths, u)[..., 11], physics(o, wrapped, u)[..., 11],
                                   atol=1e-4, rtol=1e-5)

    @torch.no_grad()
    def test_v3_cached_road_candidates_and_p0(self):
        """캐시된 도로 후보와 초기 기준 궤적의 유한성 검사"""
        from pathlib import Path
        from traj.v3 import V3
        from traj.v3_recordings import OUT
        from traj.v3_road_data import CACHE
        root = Path(__file__).parent
        shard = next((root/CACHE/"dev").glob("*.npz"), None)
        checkpoint = root/OUT/"fit/best.pt"
        if not shard or not checkpoint.exists():
            self.skipTest("requires local road cache and P0")
        net = V3().eval()
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)
        net.load_p0(state)
        loaded = net.state_dict()
        for name, value in state["model"].items():
            torch.testing.assert_close(loaded[name], value, atol=0, rtol=0)
        with np.load(shard) as data:
            x = {k: torch.from_numpy(data[k][:2]) for k in data.files}
        heads, scores = net.scorer(x["paths"], x["request"], net.encoder(x), x["features"])
        self.assertEqual(heads.shape, x["labels"].shape)
        self.assertTrue(heads.isfinite().all() and scores.isfinite().all())

    def test_v3_margin_respects_speed_tolerance_and_teacher_order(self):
        """속도 허용 범위와 교사의 후보 순서를 반영한 순위 손실"""
        from traj.v3_road_train import rank_margin
        y = torch.ones(1, 2, 9)
        use = torch.ones(1, 2, dtype=torch.bool)
        scores = torch.tensor([[.6, .7]])
        y[0, :, 8] = torch.tensor([.64, .85])
        for speed, expected in ((.998, 0.), (.90, 0.), (.89, 0.), (.49, .5)):
            y[0, 1, 3] = speed
            self.assertAlmostEqual(rank_margin(scores, y, use).item(), expected, places=6)
        y[0, 1, 3], y[0, 1, 8] = .89, .54
        self.assertAlmostEqual(rank_margin(scores, y, use).item(), .5, places=6)

    @torch.no_grad()
    def test_v3_hybrid_line_and_destination_tolerances(self):
        """정지선과 목적지 허용 오차 경계에서 혼합 정책의 점수 구분"""
        from mppi.dynamics import warm_scenes
        from traj.v3 import V3, signal_features
        from traj.v3_obs import observe
        net = V3().eval()
        scene = warm_scenes()[0]
        progress = torch.tensor([[9.99, 10., 11., 11.01]])
        for mark, legal in ((dict(lights=[[10., 2, -1.]]), [True, False, False, False]),
                            (dict(goal={"d_m": 10.}), [True, True, True, False])):
            obs, _ = observe(dict(scene, **mark))
            o = {k: torch.tensor(v)[None] for k, v in obs.items()}
            f = torch.zeros(1, 4, 16)
            f[..., 6], f[..., 7] = signal_features(o, progress, torch.zeros_like(progress))
            p = torch.zeros(1, 4, 80, 4)
            _, scores = net.scorer(p, p[..., 0], net.encoder(o), f, hybrid=True)
            self.assertEqual((scores[0] > 0).tolist(), legal)

    @torch.no_grad()
    def test_v3_previous_plan_normalisation(self):
        """이전 주행 계획을 현재 좌표계와 시간 범위로 정규화"""
        from traj.v3 import Encoder
        from traj.v3_obs import observe
        obs, _ = observe(crossing())
        o = {k: torch.tensor(v)[None] for k, v in obs.items()}
        o["prev_plan"][0, 0] = torch.tensor([50., -25., 1., 0., 10.])
        o["prev_valid"][0, 0] = 1
        encoder = Encoder().eval()
        seen = []
        encoder.ego.register_forward_pre_hook(lambda _, args: seen.append(args[0]))
        encoder(o)
        torch.testing.assert_close(seen[0][0, 50:55], torch.tensor([1., -.5, 1., 0., .5]))

    @torch.no_grad()
    def test_v3_full_empty_road_and_transfer(self):
        """빈 도로 조건과 전체 교통 모델 사이의 가중치 전이 확인"""
        from mppi.dynamics import warm_scenes
        from traj.v3_obs import observe
        from traj.v3 import Forecast, V3

        raw = warm_scenes()
        for i in (0, 3, 6):
            obs, ids = observe(raw[i])
            self.assertFalse(ids)
            self.assertFalse(obs["agents"][..., 6].any())
        model = V3().eval()
        model.load_p0({"model": Forecast().state_dict()})
        frames = [observe(raw[i])[0] for i in (0, 3, 6)]
        x = {k: torch.tensor(np.stack([f[k] for f in frames])) for k in obs}
        y = model(x)
        self.assertFalse(y["active"].any())
        self.assertTrue(all(a.isfinite().all() for a in y.values()))
        self.assertEqual(y["paths"].shape, (3, 16, 80, 6))
        self.assertEqual(y["selected_controls"].shape, (3, 80, 2))
        self.assertFalse(y["features"][..., :2].any())

    def test_v3_blind_to_labels_and_stack_decisions(self):
        """정답과 기존 제어기 결정을 변경해도 정책 입력은 동일"""
        from traj.v3_obs import observe
        sample = crossing()
        sample.update(route=[[0., 0.], [100., 0.]], lights=[[12., 2, 10.]])
        first, _ = observe(sample)
        sample["lights"][0][2] = .1
        sample["want_side"] = -1
        sample["lane_change"] = {"state": "requested"}
        sample.update(future=[[.5, 999, 0, 0, 1]], objects_future={}, teacher={"want_side": 1})
        sample["ego"]["lane_change"] = {"state": "execute", "side": 1}
        second, _ = observe(sample)
        for k in first:
            np.testing.assert_array_equal(first[k], second[k])
        sample["route"] = [[0., -4.5], [100., -4.5]]
        changed, _ = observe(sample)
        self.assertAlmostEqual(changed["corridor"][30, 1], -4.5)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA required")
    @torch.inference_mode()
    def test_v3_cuda_graph_observes_a_changed_stop(self):
        """정지 지시 변경이 CUDA 그래프의 새 입력에 반영되는지 확인"""
        from mppi.dynamics import warm_scenes
        from traj.v3 import V3
        from traj.v3_obs import observe
        from traj.v3_driver import V3Driver
        driver = V3Driver(V3(), hybrid=True)
        sample = warm_scenes()[0]
        driver.infer(observe(sample)[0])
        self.assertFalse(driver.result["features"][..., 6].any())

        sample["stop"] = {"reason": 1, "distance_m": 1.}
        choice, scores, traj, controls, _ = driver.infer(observe(sample)[0])
        self.assertTrue(driver.result["features"][..., 6].all())
        self.assertFalse(scores.any())
        self.assertEqual(choice, -1)
        self.assertTrue(np.isfinite(traj).all())
        self.assertTrue((controls[:, 1] == -4.).all())

    @torch.no_grad()
    def test_v3_same_world_for_one_or_many_candidates(self):
        """평가 후보 수가 달라도 같은 장면을 예측"""
        from traj.v3 import Forecast, relevant
        from traj.v3_obs import observe
        obs, _ = observe(crossing())
        x = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        model = Forecast().eval()
        present = torch.ones(1, 2, dtype=torch.bool)
        plan = torch.zeros(1, 2, 16, 4)
        plan[:, 1, :, 0] = torch.arange(16)*5
        full, logits = model(x, plan[:, :1], present[:, :1])
        ids = relevant(x)
        selected, score, mask = model.world(x, model.encoder(x), ids, plan, present)
        indices = ids[0, mask[0]]
        torch.testing.assert_close(selected[0, 0, mask[0]], full[0, 0, indices])
        torch.testing.assert_close(score[0, 0, mask[0]], logits[0, 0, indices])

    def test_v3_wta_ignores_unobserved_tail(self):
        """미관측 미래를 최적 후보 손실에서 제외"""
        from traj.v3_train import loss_terms
        p = torch.zeros(1, 1, 3, 16, 6, requires_grad=True)
        target = torch.ones(1, 1, 16, 3)
        valid = torch.arange(16)[None, None] < 8
        logits = torch.zeros(1, 1, 3)
        loss, count = loss_terms(p, logits, target, valid)
        self.assertEqual(count.item(), 1)
        loss.backward()
        self.assertTrue(p.grad[..., :8, :].any())
        self.assertFalse(p.grad[..., 8:, :].any())
        empty, count = loss_terms(p, logits, target, valid & False)
        self.assertEqual((empty.item(), count.item()), (0, 0))

    def test_route_limit_events_can_lower_and_raise_the_cap(self):
        """제한속도 이벤트에 따라 속도 상한 증감"""
        from traj.road_teacher import limits
        scene = dict(ego=dict(set_speed=20., speed_limit=15.), speed_limits=[[80., 25.], [30., 10.]])
        np.testing.assert_allclose(limits(scene, [0., 40., 90.]), [15., 10., 20.])

    def test_v3_brakes_for_curves_and_junctions_before_the_cap(self):
        """곡선과 교차로 진입 전 감속 시작"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher

        scene = warm_scenes()[0]
        scene["ego"].update(set_speed=25., style=dict(curve_lateral_mps2=3.))
        scene.update(curves=[[70., .06], [300., .06]],
                     junctions=[dict(d_m=130., end_m=150., cap_mps=7.)])
        world = teacher.observe(teacher.CoupledDecoder(), scene)
        cap = np.interp([0., 70., 140., 250.], world.pf.s, world.cap)
        self.assertLess(cap[0], 25.)
        self.assertAlmostEqual(cap[1], 5.)
        self.assertAlmostEqual(cap[2], 7.)
        self.assertLess(cap[3], 25.)  # the last bend lies beyond the route samples

    def test_v3_stopping_beats_progress_through_red_or_occupied_space(self):
        """적색 신호와 점유 공간 통과보다 정지를 우선"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher

        scene = warm_scenes()[0]
        decoder = teacher.CoupledDecoder()
        controls = np.zeros((2, 80, 2))
        controls[1, :, 1] = -2.
        for field, value, term in (("lights", [[45., 2, .1]], 2),
                                   ("goal", {"d_m": 45., "x": 45., "y": 0.}, 2),
                                   ("objects", [[50., 0., 0., 0., 4., 2., 0., 0, 1]], 0)):
            with self.subTest(field=field):
                frame = dict(scene, **{field: value})
                result = teacher.evaluate(decoder, frame, teacher.observe(decoder, frame), controls)
                self.assertEqual(result.safety[0, term], 0.)
                self.assertGreater(result.score[1], result.score[0])

    def test_v3_reserves_stopping_space_before_unseen_lane_tail(self):
        """관측이 끝난 차로 너머로 진행하기 전 정지 거리 확보"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher

        scene = warm_scenes()[0]
        scene["lanes"] = [dict(pts=[[-20., 0.], [90., 0.]], width_m=3.5)]
        decoder = teacher.CoupledDecoder()
        controls = np.zeros((3, 80, 2))
        controls[1, :, 1] = 1.
        controls[2, :, 1] = -1.
        result = teacher.evaluate(decoder, scene, teacher.observe(decoder, scene), controls)
        # Coasting stays visible for eight seconds but cannot stop within the remaining five metres.
        self.assertTrue(result.valid_obs_mask[0].all())
        self.assertFalse(result.valid_obs_mask[1, -1])
        self.assertEqual(result.score[0], 0.)
        self.assertEqual(result.score[1], 0.)
        self.assertGreater(result.score[2], 0.)

    def test_v3_must_be_able_to_stop_beyond_the_horizon(self):
        """예측 구간 너머의 정지 가능성 반영"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher

        scene = warm_scenes()[0]
        decoder = teacher.CoupledDecoder()
        # At 10 m/s, coasting ends 36 m short. Braking alone needs 33.3 m, plus lag and margin.
        controls = np.zeros((2, 80, 2))
        controls[1, :, 1] = -.5
        for signal in (dict(lights=[[116., 2, -1.]]), dict(lights=[[116., 1, -1.]]),
                       dict(stop=dict(reason=4, distance_m=116.)), dict(stop=dict(reason=5, distance_m=116.)), dict(stop=dict(reason=3, distance_m=116.))):
            with self.subTest(signal=signal):
                frame = dict(scene, **signal)
                world = teacher.observe(decoder, frame)
                result = teacher.evaluate(decoder, frame, world, controls)
                self.assertLess(np.interp(80., world.pf.s, world.cap), 10.)
                np.testing.assert_array_equal(result.safety[:, 2], [0., 1.])
                self.assertGreater(result.score[1], result.score[0])

        # A yellow too close to stop for is not a mandatory line.
        scene["lights"] = [[5., 1, -1.]]
        world = teacher.observe(decoder, scene)
        result = teacher.evaluate(decoder, scene, world, controls)
        self.assertEqual(result.safety[0, 2], 1.)
        self.assertEqual(result.safety[0, 3], 1.)

    def test_v3_credits_the_continuing_lane_at_a_split(self):
        """분기점에서 본선 진행에 대한 점수 보존"""
        from mppi.dynamics import warm_scenes
        from traj import v3_teacher as teacher

        scene = warm_scenes()[0]
        scene["lanes"] = [dict(pts=[[-20., 0.], [40., 0.]], on_route=True),
                          dict(pts=[[40., 0.], [150., 0.]], on_route=False),
                          dict(pts=[[-20., -3.5], [150., -3.5]], on_route=True)]
        world = teacher.observe(teacher.CoupledDecoder(), scene)
        progress = np.array([[20., 60.], [20., 60.]])
        offset = np.array([[0., 0.], [0., -3.5]])
        keep, exit_right = teacher.route_progress(world, progress, offset)
        self.assertGreater(exit_right, keep)

    def test_follower_cannot_react_to_a_later_change_of_plan(self):
        """[반응 예측](traj/plan_response.py)에서 뒤차가 미래의 자차 계획 변경에 미리 반응하지 않는다."""
        speed = np.array([12.])
        u = np.array([[[0., -3.], [0., 1.]]])
        leader = plans(speed, np.zeros_like(speed), u, Config())
        other, _ = follow(np.array([0]), np.array([20.]), np.array([15.]), speed, leader)
        np.testing.assert_allclose(other[0, 0, :2], other[0, 1, :2])
        self.assertLess(other[0, 0, -1], other[0, 1, -1])
        net = PlanResponse(9)
        change = torch.from_numpy(leader[..., 1:]-leader[..., :1]).float()
        forecast = net(torch.ones(1, 9), torch.tensor([12.]), change)
        torch.testing.assert_close(forecast[0, 0, :2], forecast[0, 1, :2])

    def test_trailer_centers_from_kingpins_and_axles(self):
        """킹핀과 차축에서 트레일러 중심 좌표 복원"""
        first = dict(c_m=1., l2_m=7., length_m=12., front_m=2.)
        ego = dict(trailer=first, hitch=math.pi/2)
        bodies = data.trailer_bodies(ego)
        np.testing.assert_allclose(bodies[0, :2], [-1., 4.])
        self.assertAlmostEqual(bodies[0, 7], 1.)
        self.assertEqual(bodies[1, 5], 0.)
        first["second"] = dict(c_m=1., l2_m=6., front_m=1., rear_m=9., hitch=-math.pi/2)
        # The second pin is (-1, 8), the rear box faces forward again.
        np.testing.assert_allclose(data.trailer_bodies(ego)[1, :3], [-5., 8., 0.], atol=1e-6)

    def test_labels_follow_ids_after_sorting_without_exposing_the_future(self):
        """정렬 후 차량 ID별 정답 연결과 미래 정보 차단"""
        scene = crossing()
        observed, ids = data.history(scene, [])
        xyv, valid = data.labels(scene, ids)
        near = 1 + ids.index("8")
        np.testing.assert_allclose(xyv[near, 3], [5., 10., 4.])
        self.assertFalse(valid[near, -1])
        scene["objects_future"] = {"17": [[.5, 3., 4., 0., 5.]]}
        scene["future"] = [[.5, 1., 2., 0., 10., 0.]]
        scene["objects_future_info"] = {"17": [5., 2., 0]}
        changed, _ = data.history(scene, [])
        for key in data.OBS:
            np.testing.assert_array_equal(observed[key], changed[key])

    def test_rigid_transform_of_the_scene_rotates_the_forecast(self):
        """장면 회전과 이동에 따라 예측 궤적도 같은 방식으로 변환"""
        obs, _ = data.history(crossing(), [])
        batch = {k: torch.from_numpy(a).unsqueeze(0) for k, a in obs.items()}
        net = TrafficNet(width=32).eval()
        with torch.inference_mode():
            before = net(**batch)[:, 1:3]
            for name in ("a_pose", "m_pose"):
                p = batch[name]
                x, y, yaw = p.unbind(-1)
                batch[name] = torch.stack((3-y, x+7, yaw+math.pi/2), -1)
            after = net(**batch)[:, 1:3]
        x, y, v = before.unbind(-1)
        torch.testing.assert_close(after, torch.stack((3-y, x+7, v), -1), atol=2e-5, rtol=1e-5)

    def test_continuous_following_excludes_a_leader_switch(self):
        """앞차가 바뀐 구간을 동일 차량 연속 추종에서 제외"""
        row = (5., 10., 9., 0, 20., 0., 0., 4.)
        track = {i: {7: row} for i in range(5)}
        self.assertEqual(len(list(matched(track))), 1)
        track[2] = {8: row}
        self.assertFalse(list(matched(track)))
