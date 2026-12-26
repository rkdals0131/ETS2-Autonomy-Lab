"""신경망의 패딩과 과거 관측에 대한 회귀 시험.

검증 수준: 통합 시험
[조향 추종](traj/tracker_kernel.py) [관절각](sim_world/hitch_kernel.py) [후보](traj/motion_model.py) [전개](sim_world/dynamics.py)
[추론](traj/policy_driver.py) [관측](traj/observation.py) [배열](../sim/src/policy_observation.hpp)
[패커](../sim/src/policy_observation.cpp) [단건 입력](../sim/src/sim_world_capi.cpp)
"""
from pathlib import Path
import math
import unittest

import numpy as np
import torch

from sim_world.dynamics import warm_scenes
from traj.policy_driver import PolicyDriver
from traj.observation import History, observe


CHECKPOINT = Path(__file__).parent/"runs/checkpoints/0935031d2e22.pt"


class DriverInput(unittest.TestCase):
    def test_branch_uses_current_trailer(self):
        """분기 첫 프레임부터 현재 트레일러 수와 관절각을 사용한다.
        [차량 운동](sim_world/dynamics.py)
        """
        from sim_world.dynamics import branch_states
        scenes = warm_scenes()
        double = next(s for s in scenes if s["ego"]["trailer"].get("second"))
        single = next(s for s in scenes if s["ego"]["trailer"] and not s["ego"]["trailer"].get("second"))
        commands = np.zeros((1, 80, 2), dtype=np.float32)
        commands[:, :10, 0] = .25
        poses = branch_states(double, commands)[0]
        self.assertGreater(float(poses[0, :, 4].abs().max()), 0.)
        self.assertEqual(branch_states(single, commands)[0].shape[-1], 4)
        torch.testing.assert_close(branch_states(double, commands)[0], poses)

    def test_cruise_preview_keeps_strict_caps(self):
        """첫 매듭의 주행 설정은 평가 상한을 바꾸지 않고 구역과 커브 앞에서 낮아진다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj.observation import DRIVING_WIDTH, WIDTH
        scene = warm_scenes()[0]
        scene["ego"].update(v=10., speed_limit=20., set_speed=25.,
                            limit_rule=dict(tolerance=.1, margin_mps=.2),
                            style=dict(curve_lateral_mps2=3., curve_deceleration_mps2=1.))
        row = np.empty(DRIVING_WIDTH, np.float32)
        def preview(**updates):
            old = observe(dict(scene, **updates))[0]
            current = observe(dict(scene, **updates), buffer=row)[0]
            np.testing.assert_array_equal(current["corridor"], old["corridor"])
            if not updates:
                self.assertEqual(current["corridor"][30, 15], 20.)
            return row[WIDTH:WIDTH+2]

        np.testing.assert_allclose(preview(), 21.8)
        np.testing.assert_allclose(preview(speed_limits=[[-1., 5., 1]]), 5.)
        np.testing.assert_allclose(preview(junctions=[dict(d_m=-1., end_m=30., cap_mps=4.)]), 4.)
        np.testing.assert_allclose(preview(curves=[[10., .03]])[1], 10.)
        # The packer applies a yield line exactly like the other lines, only while it is in force.
        rows = []
        for reason in (4, 5, 0):
            obs, _ = observe(dict(scene, stop=dict(reason=reason, distance_m=30.)), buffer=row)
            rows.append(row.copy())
        np.testing.assert_array_equal(rows[0], rows[1])
        np.testing.assert_allclose(obs["corridor_meta"][[1, 4]], 1e4)
        approach = dict(distance_m=45., clear_m=35., speed_mps=12.7)
        current, ahead = preview(ego=dict(scene["ego"], green_approach=approach))
        self.assertGreater(current, ahead)
        self.assertLess(current, 21.8)
        self.assertAlmostEqual(ahead, 12.7, places=5)
        # A 30 km/h zone 300 m ahead, past the observed road, at 0.44 m/s².
        zone = dict(distance_m=300., speed_mps=30/3.6, deceleration_mps2=.44)
        np.testing.assert_allclose(preview(ego=dict(scene["ego"], zone_approach=zone)), [18.260, 18.018], atol=.002)
        # The driver-only extension is also independent of stack decisions.
        preview(ego=dict(scene["ego"], lane_change=dict(state="wait_gap", side=1), following_time_s=1.8))
        before = row.copy()
        preview(ego=dict(scene["ego"], lane_change=dict(state="execute", side=-1), following_time_s=1.8))
        np.testing.assert_array_equal(row, before)
        # The road's limit, the headway and, without an earlier answer, the measured acceleration.
        np.testing.assert_allclose(row[WIDTH+7:], [20., 1.8, scene["ego"]["a"]])

    def test_exit_indicator_while_waiting(self):
        """출구에 접근해 빈틈을 기다리는 동안 이미 켠 방향지시등을 유지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-progress)
        [출구 점등](traj/policy_driver.py)
        """
        from traj.policy_driver import required_lanes, lane_signals
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 15] = 4.5, 4.5, 0., 60/3.6
        o["cruise"] = torch.tensor([[18.1]*7 + [60/3.6, 1.3, 0.]])
        o["ego_hist"][:, -1, 3:5] = torch.tensor([26/3.6, 0.])
        # The recorded approach on December 22, one lane to the left.
        o["corridor_meta"][:, 5:7] = torch.tensor([-1., 639.])
        self.assertEqual(float(required_lanes(o)), -1.)
        o["corridor_meta"][:, 6] = 1600.
        self.assertEqual(float(required_lanes(o)), 0.)
        o["corridor_meta"][:, 6] = 639.

        s = torch.arange(1, 81)*.7
        keep = torch.stack((s, 0*s, 0*s, 0*s+7.), -1)[None]
        def lever(previous, needed):
            args = keep, ref, torch.tensor([previous]), torch.zeros(1), torch.tensor([False]), torch.tensor([7.])
            return float(lane_signals(*args, required=torch.tensor([needed]))[0])
        self.assertEqual(lever(-1., -1.), -1.)
        self.assertEqual(lever(-1., 0.), 0.)
        self.assertEqual(lever(0., -1.), 0.)

    def test_stop_brakes_harder_for_side_contact(self):
        """전 후보 탈락 때 느린 정지로는 앞을 비스듬히 지나는 차에 닿으면 세게 멈춘다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        [비상 정지](traj/policy_driver.py)
        """
        from traj.policy_driver import _emergency_stop
        scene = warm_scenes()[0]
        scene["ego"].update(v=2., trailer=None, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))

        def strongest(objects):
            o = {k: torch.from_numpy(x)[None] for k, x in observe(dict(scene, objects=objects))[0].items()}
            return _emergency_stop(o, torch.tensor([2.]), torch.zeros(1))[1][..., 1].min().item()

        # 1초 뒤 차의 오른쪽 면은 지금 앞범퍼 옆에서 0.3 m 떨어지고 1.2 m 앞에서는 0.1 m 겹친다.
        self.assertEqual(strongest([[2., 3.3, -.3, 5., 4.22, 1.8, 0., 0, 77]]), -4.)
        self.assertEqual(strongest([]), -2.)

    def test_overtaking_on_curve(self):
        """카셀의 왼쪽 추월차를 곡선에서 놓치지 않고 평행 주행과 실제 침범을 구별한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        [측면 추월](traj/motion_model.py)
        """
        from traj import motion_model
        scene = warm_scenes()[0]
        scene["ego"].update(v=11.4, trailer=dict(c_m=.51, l2_m=7.94, length_m=13.6), hitch=.08)
        paths = torch.zeros(1, 2, 80, 6)
        s = torch.arange(1, 81)*1.14
        paths[..., 0] = 60*(s/60).sin()
        paths[..., 1] = 60*(1-(s/60).cos())
        paths[..., 2], paths[..., 4] = s/60, .12
        paths[0, 1, :, 1] += .02*s.square()

        def hit(yaw, *, lane=True, signal=0):
            scene["objects"] = [[-8.43, 4.95, yaw, 11.79, 5.28, 2.1, -.51, 0, 77]]
            scene["blinker_state"] = {"77": signal}
            o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
            ref = o["corridor"][0]
            angle = ref[:, 4]/60
            ref[:, 0], ref[:, 1] = 60*angle.sin(), 60*(1-angle.cos())-.42
            ref[:, 2], ref[:, 3] = angle.cos(), angle.sin()
            ref[:, 5], ref[:, 8] = 4.5, 4.5 if lane else 0.
            ref[:, 14] = 1.
            return motion_model.slow_contact(o, paths)[0].tolist()

        self.assertEqual(hit(-.15), [False, True])
        self.assertEqual(hit(-.25), [True, True])
        for signal in (2, 128):
            self.assertTrue(hit(-.15, signal=signal)[0])
        self.assertTrue(hit(-.15, lane=False)[0])

        # 22:19:19, a car 25 m behind on the outside of a 95 m bend, no
        # adjacent lane on the map. Its measured turn keeps it outside.
        o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
        o["agents"].zero_()
        o["agents"][0, 0, -1, :9] = torch.tensor([-20.3, 6.05, .98, -.199, 21.74, 0., 1., 21.31, -4.32])
        o["agent_attr"][0, 0] = 0.
        o["agent_attr"][0, 0, :2], o["agent_attr"][0, 0, 9] = torch.tensor([4.9, 1.8]), 1.
        o["corridor"][0, :, 8] = 0.
        o["ego_hist"][:, -1, 3] = 13.2
        s = torch.arange(1, 81)*1.32
        paths = paths[:, :1]
        paths[0, 0, :, 0], paths[0, 0, :, 1] = 95*(s/95).sin(), 95*(1-(s/95).cos())
        paths[0, 0, :, 2] = s/95
        self.assertTrue(motion_model.slow_contact(o, paths).item())
        before = -.2-.5*21.74/95
        o["agents"][0, 0, -2, 2:7] = torch.tensor([math.cos(before), math.sin(before), 21.7, 0., 1.])
        self.assertFalse(motion_model.slow_contact(o, paths).item())
        # Turning into the truck's lane instead stays a contact.
        o["agents"][0, 0, -2, 2:4] = torch.tensor([1., 0.])
        self.assertTrue(motion_model.slow_contact(o, paths).item())

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA 필요")
    def test_coupled_cuda_trajectory(self):
        """곡선과 정지 장면에서 CUDA 추론이 학습용 추종기의 조향과 두 관절각을 유지한다."""
        from traj import motion_model, policy_model
        obs, _ = observe(warm_scenes()[0])
        o = {k: torch.as_tensor(v, device="cuda").unsqueeze(0).repeat_interleave(3, 0)
             for k, v in obs.items()}
        o["ego_hist"][:, -1, 3] = torch.tensor([0., 7., 22.], device="cuda")
        rig = o["rig_bodies"]
        rig[:, 1::2, 9] = 1.
        rig[:, 1::2, 6:9] = torch.tensor([[.5, 7., .15], [1., 8., -.1]], device="cuda")
        c = o["corridor"]
        theta = c[..., 4] / 200
        c[..., 0] = 200 * theta.sin()
        c[..., 1] = 200 * (1 - theta.cos())
        c[..., 2], c[..., 3] = theta.cos(), theta.sin()
        with torch.random.fork_rng(devices=[torch.cuda.current_device()]):
            torch.manual_seed(221337)
            for cls in (motion_model.Proposal, policy_model.IntentProposal):
                model = cls().cuda().eval()
                enc = torch.randn(3, 8, motion_model.D, device="cuda"), torch.ones(3, 8, device="cuda", dtype=torch.bool)
                with torch.no_grad():
                    reference = model(o, enc)
                with torch.inference_mode():
                    actual = model(o, enc)
                for a, b in zip(actual, reference):
                    torch.testing.assert_close(a, b, rtol=1e-5, atol=1e-5)

    def test_recorded_history(self):
        """녹화 시각으로 이력을 선택하고 이전 궤적은 현재 좌표로 옮기며 미래 정답을 읽지 않는다."""
        old = dict(warm_scenes()[0], pose=[1., 0., 0.], stamp_s=10.02,
                   objects=[[6., 0., 0., 1., 4., 2., 0., 0, 11]])
        now = dict(old, t=.4, stamp_s=10.46, pose=[2., 0., 0.], objects_future={"11": object()})
        obs, ids = observe(now, [old], road_input=False)
        self.assertEqual(ids, ["11"])
        self.assertEqual(obs["agents"][0, 3, 0], 5.)
        self.assertEqual(obs["ego_hist"][3, 0], -1.)
        self.assertNotIn("corridor", obs)
        # 실시간 이력은 제출한 장면과 제어열 기준으로 다음 주기의 입력을 만든다.
        history = History()
        history.remember(old, [[0., 0., 0., 0., 5.], [1., 5., 0., 0., 5.]])
        live, _ = observe(now, history)
        self.assertEqual(live["prev_plan"][0, 0], 3.5)
        self.assertEqual(live["prev_valid"].sum(), 1)

    @unittest.skipUnless(torch.cuda.is_available() and CHECKPOINT.is_file(), "CUDA와 종단 가치 가중치가 필요합니다.")
    def test_stop_and_padding(self):
        """채워진 배치와 패딩 배치에서 정지차가 있는 행만 제동하고 나머지 행의 판단을 유지한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        scene = warm_scenes()[0]
        scene["ego"].update(v=5.3/3.6, trailer=None, steer=.015, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        blocked = dict(scene, objects=[[7.30, -.2, 0., 0., 4.27, 1.78, 0., 0, 77]])
        # 같은 워커에서 분기 모드를 바꿨다가 돌아올 때도 원래 그래프의 제동 결과를 읽는다.
        engine = PolicyDriver(CHECKPOINT, batch_size=16, safety_limits=True)
        for safety_limits in (True, False, True):
            engine.select_mode(safety_limits)
            for n in (16, 3):
                for i in range(n):
                    observe(blocked if i % 2 == 0 else scene, buffer=engine.rows[i])
                    engine.state[i] = scene["ego"]["v"], .015, 0, 0, 1
                actions = engine.replay(n)
                self.assertEqual(len(actions.choice), n)
                self.assertFalse(actions.all_zero[1::2].any())
                self.assertFalse(actions.zero_mask[1::2].any())
                if safety_limits:
                    self.assertTrue(actions.all_zero[::2].all())
                    self.assertTrue((actions.choice[::2] == -1).all())
                    self.assertTrue((actions.zero_mask[::2] & 1).all())
                    # The parked car's rear is 0.51 m from the bumper.
                    self.assertTrue((actions.traj[::2, :, 0].max(1) < .507).all())
                    self.assertTrue((actions.traj[::2, -1, 3] == 0).all())
                else:
                    self.assertFalse(actions.all_zero[::2].any())
                if n == 16:
                    clear = actions.controls[1].copy()
                else:
                    np.testing.assert_array_equal(actions.controls[1], clear)
