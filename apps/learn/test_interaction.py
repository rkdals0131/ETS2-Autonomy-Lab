"""Recording-time separation and coordinate invariants of traffic forecasting.

검증 수준: 구성요소 시험  [interaction](traj/interaction.py) [motion_model](traj/motion_model.py) [observation](traj/observation.py) [policy_driver](traj/policy_driver.py) [제어 응답](../sim/python/traj_policy.py)
"""
import math
import unittest

import numpy as np
import torch

from bev.test_agents import straight_sample
from sim_world.dynamics import Config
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
    def test_lane_lever(self):
        """차로 안의 흔들림과 잠깐의 이탈은 무시하고 실제 인접 차로 진입 방향을 게임 부호로 변환한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj.policy_driver import lane_lever as direction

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
        from traj.policy_driver import lane_signals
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
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import slow_contact
        from traj.observation import observe
        scene = warm_scenes()[0]
        scene["ego"].update(trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        scene["objects"] = [[9.8, 0., 0., 1., 4.27, 1.78, 0., 0, 77]]
        obs, _ = observe(scene)
        batch = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        paths = torch.zeros(1, 2, 80, 6)
        paths[0, :, :, 0] = torch.arange(1, 81)*.1*torch.tensor([[1.], [2.]])
        self.assertEqual(slow_contact(batch, paths).tolist(), [[False, True]])

    def test_followers_and_crossing(self):
        """뒤따르는 저속 차량은 현재 위치에서 검사하고 옆 차로 합류와 횡단은 계속 투영한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import slow_contact
        from traj.observation import observe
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
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import slow_contact
        from traj.observation import observe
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
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import slow_contact
        from traj.observation import observe
        scene = warm_scenes()[0]
        scene["ego"].update(v=0., trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        # 1초 뒤 차 중심은 (6.84, 2.06)이다. 멈춘 트럭의 앞머리 옆에서는 0.4 m 떨어지고,
        # 3 m 나간 트럭의 앞머리 옆에서는 0.3 m 겹친다.
        scene["objects"] = [[2., 3.3, -.25, 5., 4.22, 1.8, 0., 0, 77]]
        paths = torch.zeros(1, 2, 80, 6)
        paths[0, 1, :, 0] = torch.arange(1, 81)*.3
        o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
        self.assertEqual(slow_contact(o, paths)[0].tolist(), [False, True])

    def test_stopped_vehicle(self):
        """5단 공회전 중 앞차와 겹치는 후보만 차단하고 빈 경로의 목적지에서도 정지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from pathlib import Path
        from sim_world.dynamics import warm_scenes
        from traj.policy_driver import PolicyDriver
        from traj.observation import observe
        checkpoint = Path(__file__).parent / "runs/checkpoints/0935031d2e22.pt"
        if not checkpoint.is_file() or not torch.cuda.is_available():
            self.skipTest("종단 가치 모델과 CUDA 필요")
        driver = PolicyDriver(checkpoint, safety_limits=True)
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

    def test_blinker_state(self):
        """차량 정렬 후에도 좌회전, 우회전, 꺼짐, 미관측을 ID별로 구분한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from sim_world.dynamics import warm_scenes
        from traj.observation import observe
        scene = warm_scenes()[0]
        scene["objects"] = [[30 - i*4, 0, 0, 5, 4.5, 1.9, 0, 0, i] for i in (1, 2, 3, 4)]
        scene["blinker_state"] = {"1": 1, "2": 2, "3": 0}
        obs, ids = observe(scene)
        for key, channel in {"1": 2, "2": 3, "3": 1, "4": 0}.items():
            np.testing.assert_array_equal(obs["agent_attr"][ids.index(key), 8:], np.eye(4)[channel])

    def test_game_scene(self):
        """실게임의 빈 연결부와 정지·후진·시간 단절 입력에서도 같은 단독 트랙터 제어열을 반환한다.
        [실게임 장면](../../ros2/src/ets2_autonomy/src/planning/neural_scene.hpp)
        [제어열 형식](../../ros2/src/ets2_autonomy/src/control/neural_drive.hpp)
        """
        import json
        from pathlib import Path
        from sim_world.dynamics import warm_scenes
        from traj.policy_driver import PolicyDriver
        from traj.observation import observe
        checkpoint = Path(__file__).parent / "runs/checkpoints/0935031d2e22.pt"
        if not checkpoint.is_file() or not torch.cuda.is_available():
            self.skipTest("종단 가치 모델과 CUDA 필요")
        driver = PolicyDriver(checkpoint)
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
        """[종단 가치](traj/motion_model.py)는 장면과 궤적이 같으면 직전 계획과의 차이에 영향을 받지 않는다."""
        from traj.motion_model import TrajectoryModel, terminal_features
        from traj.observation import observe
        from sim_world.dynamics import warm_scenes
        obs, _ = observe(warm_scenes()[0])
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        net = TrajectoryModel().eval()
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

    def test_value_after_plan(self):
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

    def test_terminal_lane_connection(self):
        """[경로 진행률](../../docs/requirements.md#req-ets-progress) 구성요소 시험

        후보가 도달한 차로별로 전방 40 m 중 목적지로 이어지는 거리를 구분한다.
        """
        from traj.motion_model import terminal_features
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

    def test_terminal_road_features(self):
        """정지선 속도와 합법적인 옆 차로 및 목적지로 이어지는 전방 구간을 반영한다."""
        from traj.motion_model import terminal_features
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
    def test_terminal_weight_and_bridge(self):
        """종단 가치의 가중치만 바꿔도 브리지가 읽는 궤적과 제어 명령 형식을 유지한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory) [공용 점수](traj/scorer.py)
        """
        import json
        from pathlib import Path
        from apps.sim.python.traj_policy import Policy
        from sim_world.dynamics import warm_scenes
        from traj.observation import observe
        from traj.scorer import total_score
        checkpoint = Path(__file__).parent/"runs/checkpoints/03210062be70.pt"
        if not checkpoint.is_file():
            self.skipTest("종단 가치 모델 필요")
        scene = next(x for x in warm_scenes() if x["objects"])
        obs, _ = observe(scene)
        for weight in (0., 2.):
            policy = Policy(neural=checkpoint, value_weight=weight)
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
                previous = checkpoint.parents[1]/"fixtures/terminal_reference.pt"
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
            self.assertEqual(msg["branch"], "neural-only")
            path, u = np.array(msg["traj"]), msg["controls"]
            self.assertTrue(path.shape[1] == 5 and (np.diff(path[:, 0]) > 0).all())
            self.assertGreater(u["dt"], 0)
            self.assertGreater(len(u["accel"]), 0)
            self.assertEqual(len(u["steer"]), len(u["accel"])+1)
            self.assertAlmostEqual(len(u["accel"])*u["dt"], path[-1, 0])

    def test_courtesy_active_backward_compat(self):
        """교통 양보 점수의 호환성과 공동 역전파 [통합 시험](../../docs/requirements.md#req-ets-traffic)"""
        from pathlib import Path
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import TrajectoryModel, load_trajectory_weights
        from traj.observation import observe
        scene = warm_scenes()[0]
        scene["objects"] = [[25, 0, 0, 0, 4, 2, 0, 0, 7], [0, 4, 0, 9, 4, 2, 0, 0, 8]]
        o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
        net = TrajectoryModel().eval()
        path = Path(__file__).parent/"runs/checkpoints/0660b2690367.pt"
        if path.exists():
            legacy = torch.load(path, map_location="cpu", weights_only=True)["model"]
        else:
            legacy = net.state_dict()
            del legacy["scorer.courtesy_active"]
            del legacy["scorer.court_gain"]
        net.scorer.courtesy_active.fill_(True)
        load_trajectory_weights(net, {"model": legacy})
        self.assertFalse(net.scorer.courtesy_active)
        self.assertEqual(net.scorer.court_gain.item(), 0.)
        with torch.no_grad():
            result = net(o)
            self.assertEqual(result["active"].sum().item(), 2)
            enc = net.encoder(o)
            features = result["features"].clone()
            def rescore(decel):
                features[..., 4] = decel
                from traj.motion_model import terminal_features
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

    def test_proposal_current_offset(self):
        """현재 횡편차를 기준으로 제안 궤적 생성"""
        from traj.motion_model import K, Proposal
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

    def test_dense_rear_approach(self):
        """밀집 교통에서 후방 접근 차량 보존"""
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import relevant
        from traj.observation import observe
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
        from sim_world.dynamics import warm_scenes
        from traj_policy import Policy
        from bag_parity import replay_decisions
        model = REPO / "apps/learn/runs/checkpoints/0935031d2e22.pt"
        with tempfile.TemporaryDirectory() as tmp:
            for safety_limits in (False, True):
                folder = Path(tmp)/"neural" if safety_limits else Path(tmp)
                log = folder/f"neural-20261218-00000{int(safety_limits)}.jsonl.gz"
                log.parent.mkdir(exist_ok=True)
                m = Policy(neural=model, safety_limits=safety_limits, log=log)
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
        [메모리 전달](../sim/src/city_vec_capi.cpp) [관측](../sim/src/policy_observation.cpp)"""
        from traj.branching import CityVec, read, sample
        from traj.observation import views
        from traj.policy_driver import PolicyDriver
        from traj.splits import REPO
        root = REPO
        model = root / "apps/learn/runs/checkpoints/0935031d2e22.pt"
        if not model.exists() or not (root / "apps/sim/build/city_vec.dll").exists():
            self.skipTest("종단 가치 and CityVec required")
        live, batch = PolicyDriver(model, commands=False), PolicyDriver(model)
        for row in read(root/"apps/sim/scenarios/policy_demo.json")["runs"]:
            if row["case"] not in ("open", "stop", "city"):
                continue
            args = row["args"]
            for opt in ("--graph", "--junctions", "--route", "--signals"):
                if opt in args:
                    args[args.index(opt)+1] = str(root / args[args.index(opt)+1])
            live.reset_episode(0)
            with CityVec(1) as pool:
                pool.configure(0, args, safety_limits=False)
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
        from traj.policy_driver import PolicyDriver
        from traj.splits import REPO
        root = REPO
        checkpoint = root / "apps/learn/runs/checkpoints/0935031d2e22.pt"
        if not checkpoint.exists() or not (root / "apps/sim/build/city_vec.dll").exists():
            self.skipTest("종단 가치 and CityVec required")
        row = next(r for r in read(root/"apps/sim/scenarios/policy_demo.json")["runs"]
                   if r["case"] == "open")
        args = row["args"]
        for opt in ("--graph", "--junctions", "--route"):
            args[args.index(opt)+1] = str(root / args[args.index(opt)+1])
        driver = PolicyDriver(checkpoint)
        with CityVec(2, threads=2) as pool:
            pool.configure(0, args, safety_limits=False)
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

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA required")
    @torch.inference_mode()
    def test_driver_dense_graph(self):
        """혼잡 장면에서 CUDA 그래프 반복 실행과 진단 결과 확인"""
        from pathlib import Path
        from sim_world.dynamics import warm_scenes
        from traj.policy_driver import PolicyDriver
        from traj.observation import observe
        checkpoint = Path(__file__).parent/"runs/checkpoints/c3a705103acd.pt"
        if not checkpoint.exists():
            self.skipTest("requires local r0")
        driver = PolicyDriver(checkpoint)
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
    def test_shared_lattice_and_student_scores(self):
        """같은 후보 궤적에 대한 학생 정책 점수 경로 대조"""
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import TrajectoryModel, physics, terminal_features
        from traj.observation import observe
        obs, _ = observe(warm_scenes()[6])
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        net = TrajectoryModel().eval()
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
    def test_cached_road_candidates_and_p0(self):
        """캐시된 도로 후보와 초기 기준 궤적의 유한성 검사"""
        from pathlib import Path
        from traj.motion_model import TrajectoryModel
        root = Path(__file__).parent
        shard = next((root/"runs/fixtures/road").glob("*.npz"), None)
        checkpoint = root/"runs/checkpoints/7e92caf2a7e2.pt"
        if not shard or not checkpoint.exists():
            self.skipTest("requires local road cache and P0")
        net = TrajectoryModel().eval()
        state = torch.load(checkpoint, map_location="cpu", weights_only=True)
        net.load_forecast(state)
        loaded = net.state_dict()
        for name, value in state["model"].items():
            torch.testing.assert_close(loaded[name], value, atol=0, rtol=0)
        with np.load(shard) as data:
            x = {k: torch.from_numpy(data[k][:2]) for k in data.files}
        heads, scores = net.scorer(x["paths"], x["request"], net.encoder(x), x["features"])
        self.assertEqual(heads.shape, x["labels"].shape)
        self.assertTrue(heads.isfinite().all() and scores.isfinite().all())

    @torch.no_grad()
    def test_safety_limits_line_and_destination_tolerances(self):
        """정지선과 목적지 허용 오차 경계에서 혼합 정책의 점수 구분"""
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import TrajectoryModel, signal_features
        from traj.observation import observe
        net = TrajectoryModel().eval()
        scene = warm_scenes()[0]
        progress = torch.tensor([[9.99, 10., 11., 11.01]])
        for mark, legal in ((dict(lights=[[10., 2, -1.]]), [True, False, False, False]),
                            (dict(goal={"d_m": 10.}), [True, True, True, False])):
            obs, _ = observe(dict(scene, **mark))
            o = {k: torch.tensor(v)[None] for k, v in obs.items()}
            f = torch.zeros(1, 4, 16)
            f[..., 6], f[..., 7] = signal_features(o, progress, torch.zeros_like(progress))
            p = torch.zeros(1, 4, 80, 4)
            _, scores = net.scorer(p, p[..., 0], net.encoder(o), f, safety_limits=True)
            self.assertEqual((scores[0] > 0).tolist(), legal)

    @torch.no_grad()
    def test_previous_plan_normalisation(self):
        """이전 주행 계획을 현재 좌표계와 시간 범위로 정규화"""
        from traj.motion_model import Encoder
        from traj.observation import observe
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
    def test_full_empty_road_and_transfer(self):
        """빈 도로 조건과 전체 교통 모델 사이의 가중치 전이 확인"""
        from sim_world.dynamics import warm_scenes
        from traj.observation import observe
        from traj.motion_model import Forecast, TrajectoryModel

        raw = warm_scenes()
        for i in (0, 3, 6):
            obs, ids = observe(raw[i])
            self.assertFalse(ids)
            self.assertFalse(obs["agents"][..., 6].any())
        model = TrajectoryModel().eval()
        model.load_forecast({"model": Forecast().state_dict()})
        frames = [observe(raw[i])[0] for i in (0, 3, 6)]
        x = {k: torch.tensor(np.stack([f[k] for f in frames])) for k in obs}
        y = model(x)
        self.assertFalse(y["active"].any())
        self.assertTrue(all(a.isfinite().all() for a in y.values()))
        self.assertEqual(y["paths"].shape, (3, 16, 80, 6))
        self.assertEqual(y["selected_controls"].shape, (3, 80, 2))
        self.assertFalse(y["features"][..., :2].any())

    def test_blind_to_labels_and_stack_decisions(self):
        """정답과 기존 제어기 결정을 변경해도 정책 입력은 동일"""
        from traj.observation import observe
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
    def test_cuda_graph_observes_a_changed_stop(self):
        """정지 지시 변경이 CUDA 그래프의 새 입력에 반영되는지 확인"""
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import TrajectoryModel
        from traj.observation import observe
        from traj.policy_driver import PolicyDriver
        driver = PolicyDriver(TrajectoryModel(), safety_limits=True)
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
    def test_same_world_for_one_or_many_candidates(self):
        """평가 후보 수가 달라도 같은 장면을 예측"""
        from traj.motion_model import Forecast, relevant
        from traj.observation import observe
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

    def test_multilane_exit(self):
        """두세 차로 떨어진 출구로 한 차로 접근하면 직진과 반대 이동보다 유리하다.
        [구성요소 시험](../../docs/requirements.md#req-ets-progress)
        [입력 계산](traj/motion_model.py)"""
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import physics
        from traj.observation import observe

        for delta in (-3, 2, 0):
            scene = warm_scenes()[0]
            if delta:
                scene["exit_need"] = dict(delta=delta, distance_m=160.)
            obs, _ = observe(scene)
            self.assertEqual(tuple(obs["corridor_meta"][5:]), (delta, 160. if delta else -1.))
            ref = obs["corridor"]
            ref[:, 8] = 3.5
            ref[:, 9] = -3.5
            ref[:, 5] = 3.5
            ref[:, 10:13] = 0
            ref[:, 15] = 10.
            paths = torch.zeros(1, 3, 80, 6)
            paths[..., 0] = torch.arange(1, 81)
            paths[0, :, :, 1] = torch.tensor([[3.5], [0.], [-3.5]]) * (1 if delta <= 0 else -1)
            expected = [1., .5, 0.] if delta else [1., 1., 1.]
            o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
            f = physics(o, paths, torch.zeros_like(paths[..., :2]))
            torch.testing.assert_close(f[0, :, 9], torch.tensor(expected))

    def test_boundary_between_traffic_samples(self):
        """0.2초의 6 cm 이탈은 0.5초에 회랑으로 복귀해도 검출한다. 충돌용 차체는 유지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        [차체](traj/motion_model.py)"""
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import physics, boundary_corners
        from traj.observation import observe
        scene = warm_scenes()[0]
        scene["ego"].update(trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        scene["route"] = [[0., 0.], [260., 0.]]
        scene["objects"] = []
        obs, _ = observe(scene)
        obs["corridor"][:, 6] = 1.75
        obs["corridor"][:, 7] = -1.75
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        paths = torch.zeros(1, 2, 80, 6)
        paths[0, 0, 1, 1] = .56
        paths[0, 1, 1, 1] = .54
        corners = boundary_corners(paths, o["rig_bodies"])
        torch.testing.assert_close(corners[0, 0, 0, 0, :, 0], torch.tensor([-1., -1., 5.2, 5.2]))
        self.assertAlmostEqual(float(obs["rig_bodies"][0, 0]+obs["rig_bodies"][0, 4]), 4.658, places=5)
        edge = physics(o, paths, torch.zeros_like(paths[..., :2]))[0, :, 5]
        torch.testing.assert_close(edge, torch.tensor([.06, .04]))

    def test_parallel_lane_progress(self):
        """현재 차로와 옆 차로의 진행률 비교
        [단위 시험](../../docs/requirements.md#req-ets-progress)"""
        from sim_world.dynamics import warm_scenes
        from traj.motion_model import physics
        from traj.observation import observe
        scene = warm_scenes()[0]
        obs, _ = observe(scene)
        ref = obs["corridor"]
        ref[:, 8] = 3.5
        ref[:, 11] = True
        ref[:, 5] = 3.5
        ref[:, 15] = 10.
        paths = torch.zeros(1, 3, 80, 6)
        paths[..., 0] = torch.arange(1, 81)
        paths[0, :, :, 1] = torch.tensor([[0.], [3.5], [8.]])
        o = {k: torch.from_numpy(v)[None] for k, v in obs.items()}
        for own, expected in ((True, [1., .60, 0.]), (False, [0., 1., 0.])):
            ref[:, 10] = own
            f = physics(o, paths, torch.zeros_like(paths[..., :2]))
            torch.testing.assert_close(f[0, :, 9], torch.tensor(expected))

    def test_no_reserved_routes_in_learning(self):
        """공식 주행이 직접 또는 입력 경로로 섞여도 수집 전에 거절한다. [경로 분할](traj/splits.py)"""
        from traj import splits
        for strip in ("s56-lyon", "s57-reims", "s63-stuttgart", "s68-hamburg", "s68-leipzig", "game-13"):
            with self.assertRaises(ValueError):
                splits.check_split("train", strip)
            with self.assertRaises(ValueError):
                splits.check_split("dev", splits.DEV[0], f"maps/{strip}.json")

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
