"""V3의 패딩과 과거 관측에 대한 회귀 시험.

검증 수준: 통합 시험
[조향 추종](traj/tracker_kernel.py) [관절각](mppi/hitch_kernel.py) [후보](traj/v3.py) [전개](mppi/planner.py)
[추론](traj/v3_driver.py) [관측](traj/v3_obs.py) [배열](../sim/src/v3_observation.hpp)
[패커](../sim/src/v3_observation.cpp) [단건 입력](../sim/src/mppi_world_capi.cpp)
"""
from pathlib import Path
import math
import unittest

import numpy as np
import torch

from mppi.planner import warm_scenes
from traj.v3_driver import V3Driver
from traj.v3_obs import History, observe


CHECKPOINT = Path(__file__).parent/"runs/v3-stage5/v3/r0_s5/best.pt"


class DriverInput(unittest.TestCase):
    def test_cruise_preview_keeps_strict_caps(self):
        """첫 매듭의 주행 설정은 평가 상한을 바꾸지 않고 구역과 커브 앞에서 낮아진다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj.v3_obs import DRIVING_WIDTH, WIDTH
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

    def test_road_demand(self):
        """빈 직선에서 초반 가속과 관측 끝 제동 여유를 함께 확보하고 합류 중인 차량에는 미리 감속한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        [가속 후보와 순위](traj/cruise.py)
        """
        from traj import v3, v4
        from traj.cruise import RoadDemand
        scene = warm_scenes()[0]
        scene["ego"].update(v=18., speed_limit=22., set_speed=22.)
        o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
        ref = o["corridor"]
        ref[..., 15] = 22.
        o["corridor_meta"][:, 0] = 260.
        free = RoadDemand(o)
        self.assertGreater(float(free.request), 0.)
        for proposal in (v3.Proposal(), v4.RoadIntentProposal()):
            requests = free.requests(o, proposal.cruise_limits(), torch.zeros(1, v3.K, 8, 2))
            u = torch.nn.functional.interpolate(torch.cat((requests[..., :1], requests), -1),
                                                size=81, mode="linear", align_corners=True)[..., 1:]
            path, _ = v3.rollout(o, torch.stack((torch.zeros_like(u), u), -1))
            room = 260.-path[..., 0]-v3.scorer.EGO_FRONT_M
            reserve = room-path[..., 3].square()/(2*v3.CFG.stop_decel)
            self.assertTrue(((requests[..., 0] > .5) & (reserve.amin(-1) >= 0)).any())
            self.assertTrue((requests.amax(-1) <= 0).any())

        # A slower vehicle outside the lane is closing laterally.
        o["agents"][0, 0, -1, :7] = torch.tensor([40., -3., .98, .2, 7., 0., 1.])
        o["agent_attr"][0, 0, 0] = 4.
        self.assertLess(float(RoadDemand(o).request), 0.)
        o["agents"][0, 0, -1, 3] = -.2
        self.assertEqual(float(RoadDemand(o).request), float(free.request))

    def test_rolling_headway(self):
        """이동하는 앞차와 속도가 같아도 설정한 시간 간격이 부족하면 감속하고, 간격이 충분하면 가속한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-follow)
        [차간 거리](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        from traj.scorer import EGO_FRONT_M
        scene = warm_scenes()[0]
        scene["ego"].update(v=10., speed_limit=22., set_speed=22.)
        o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
        o["cruise"] = torch.tensor([[22.]*7 + [0., 2., 0.]])
        o["ego_hist"][:, -1, 4] = 0.
        # A 20 m bumper gap at 10 m/s clears the 1.3 s headway plus the
        # 5 m standstill gap, but falls short with a 2 s headway.
        o["agents"][0, 0, -1, :7] = torch.tensor([EGO_FRONT_M+22., 0., 1., 0., 10., 0., 1.])
        o["agent_attr"][0, 0, 0] = 4.
        self.assertLess(float(RoadDemand(o).request), 0.)
        o["cruise"][0, 8] = 1.3
        self.assertGreater(float(RoadDemand(o).request), 0.)

    def test_lead_on_a_merging_lane(self):
        """합류점까지 트레일러 끝이 빠져나갈 수 없으면 합쳐지는 차로의 앞차를 따른다.
        [구성요소 시험](../../docs/requirements.md#req-ets-follow)
        [합류하는 앞차](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[0, :, 0] = torch.arange(-30., 261.)
        ref[..., 1], ref[..., 2], ref[..., 3], ref[..., 4] = 0., 1., 0., ref[..., 0]
        ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 14], ref[..., 15] = 4.5, 0., -4.5, 1., 55/3.6
        o["corridor_meta"][:, 1], o["corridor_meta"][:, 5] = 1e4, 0.
        o["ego_hist"][:, -1, 3:5] = torch.tensor([15., 0.])
        o["agents"].zero_()
        # The car on the merging lane in Kassel, six seconds before the contact.
        o["agents"][0, 0, -1, :7] = torch.tensor([22.1, -4.5, 1., 0., 11.2, 0., 1.])
        o["agent_attr"][0, 0, :2] = torch.tensor([4.5, 1.85])
        parallel = RoadDemand(o)
        self.assertEqual(float(parallel.distance), float("inf"))
        ref[0, 104:, 9] = -3.
        self.assertLess(float(RoadDemand(o).request), 0.)
        # At 25 m/s against 5 m/s the 17 m rig is past it within 60 m.
        o["ego_hist"][:, -1, 3] = 25.
        o["agents"][0, 0, -1, 0], o["agents"][0, 0, -1, 4] = 8., 5.
        self.assertEqual(float(RoadDemand(o).distance), float("inf"))

        # On a motorway ramp at 22:11:26 the car was 4 m ahead and 11 m/s
        # slower. No brake drops in behind it, so the pass goes on.
        o["ego_hist"][:, -1, 3] = 23.81
        o["agents"][0, 0, -1, :7] = torch.tensor([12.23, -4.5, 1., 0., 12.68, 0., 1.])
        self.assertEqual(float(RoadDemand(o).distance), float("inf"))

    def test_neighbour_beside_the_trailer_where_lanes_meet(self):
        """합류점까지 나란히 달리는 차에는 필요한 만큼 미리 감속하고, 반대쪽 차로가 비어 있으면 그쪽을 허용한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-follow)
        [합류 차로의 옆 차](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[0, :, 0] = torch.arange(-30., 261.)
        ref[..., 1], ref[..., 2], ref[..., 3], ref[..., 4] = 0., 1., 0., ref[..., 0]
        ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 14], ref[..., 15] = 4.5, 0., -4.5, 1., 60/3.6
        o["corridor_meta"][:, 1], o["corridor_meta"][:, 5] = 1e4, 0.
        o["ego_hist"][:, -1, 3:5] = torch.tensor([12., 0.])
        o["agents"].zero_()
        # Beside the trailer as in Kassel, at the truck's speed, the lanes meeting in 65.2 m.
        o["agents"][0, 0, -1, :7] = torch.tensor([-4.8, -4.5, 1., 0., 12., 0., 1.])
        o["agent_attr"][0, 0, :2] = torch.tensor([4.8, 1.85])
        self.assertGreater(float(RoadDemand(o).request), 0.)
        ref[0, 95:, 9] = -3.
        # Its rear needs 60+5+12.4 m more, 6.45 s: 60 = 12*6.45-a*6.45**2/2, a = 0.84 m/s^2.
        # The plan brakes slightly more at first and eases off.
        o["ego_hist"][:, -1, 3] = 12.
        self.assertAlmostEqual(float(RoadDemand(o).request), -.837, delta=.06)
        # In 100 m there is time for a free lane on the left instead.
        ref[0, 95:, 9], ref[0, 135:, 9] = -4.5, -3.
        waiting = RoadDemand(o)
        self.assertLess(float(waiting.request), 0.)
        side = torch.tensor([[[1.], [-1.]]])
        self.assertEqual(waiting.allows_lane(side).flatten().tolist(), [False, False])
        ref[..., 8], ref[..., 11] = 4.5, 1.
        moving = RoadDemand(o)
        self.assertEqual(moving.allows_lane(side).flatten().tolist(), [True, False])
        self.assertGreater(float(moving.request), 0.)

    def test_own_lane_ends_beside_a_neighbour(self):
        """트럭이 있는 차로가 끝나는데 옆 차와 나란하면 그 차 뒤로 들어갈 간격을 미리 만든다.
        [구성요소 시험](../../docs/requirements.md#req-ets-follow)
        [끝나는 차로에서 양보](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        # In Kassel the truck holds the left lane, 4.5 m from its reference.
        ref[0, :, 0] = torch.arange(-30., 261.)
        ref[..., 1], ref[..., 2], ref[..., 3], ref[..., 4] = -4.5, 1., 0., ref[..., 0]
        ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 14], ref[..., 15] = 4.5, 4.5, 0., 1., 60/3.6
        o["corridor_meta"][:, 1], o["corridor_meta"][:, 5] = 1e4, 0.
        o["ego_hist"][:, -1, 3:5] = torch.tensor([12., 0.])
        o["agents"].zero_()
        o["agents"][0, 0, -1, :7] = torch.tensor([-4.8, -4.5, 1., 0., 12., 0., 1.])
        o["agent_attr"][0, 0, :2] = torch.tensor([4.8, 1.85])
        self.assertGreater(float(RoadDemand(o).request), 0.)
        # The lane ends 113.2 m ahead of the axle: 60 m to the start of a four second move,
        # the same 0.84 m/s^2 as for a lane that joins there.
        ref[0, 30+114:, 8] = 0.
        self.assertAlmostEqual(float(RoadDemand(o).request), -.837, delta=.06)
        # With 40 m left it keeps to the gentle limit instead of driving on.
        ref[0, 30+40:, 8] = 0.
        self.assertAlmostEqual(float(RoadDemand(o).request), -2., delta=.1)

    def test_leaving_the_lead_lane(self):
        """점등 후 앞차 옆으로 나오면 같은 차로 추종 감속만 풀고 상대속도에 필요한 제동은 유지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-follow)
        [차로 변경 중 추종](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        scene = warm_scenes()[0]
        scene["ego"].update(v=10., speed_limit=22., set_speed=22.)
        o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
        ref = o["corridor"][0]
        # Moving to the left. In the ego frame the previous lane and the
        # car on it recede to the right by 0.1 m per metre forward.
        ref[:, 1] = -1.-.1*ref[:, 0]
        ref[:, 2:4] = torch.tensor([1., -.1])/1.01**.5
        o["agents"][0, 0, -1, :7] = torch.tensor([23., -3.3, .995, -.1, 6., 0., 1.])
        o["agent_attr"][0, 0, :2] = torch.tensor([4., 2.])
        waiting = RoadDemand(o)
        o["ego_hist"][0, -1, 8] = -1.
        passing = RoadDemand(o)
        self.assertGreater(float(passing.request), float(waiting.request))
        self.assertLess(float(passing.request), 0.)

    def test_diverging_lane(self):
        """갈라진 중심선과 단순히 열린 옆 차로는 좇지 않고 필수 출구 방향으로는 이동한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj import v3
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[..., 5] = 3.5
        ref[..., 8], ref[..., 9] = 8., -3.5
        proposal = v3.Proposal()
        at = ref[:, None, 30:38].expand(-1, v3.K, -1, -1)
        _, paths = proposal.lateral_profile(ref, at, torch.zeros_like(at[..., 0]), RoadDemand(o))
        left, right = proposal.side > 0, proposal.side < 0
        self.assertLess(float(paths[0, left].amax())+1.275, 3.5/2)
        self.assertLess(float(paths[0, right].abs().amax())+1.275, 3.5/2)
        o["corridor_meta"][:, 5:7] = torch.tensor([1., 120.])
        _, paths = proposal.lateral_profile(ref, at, torch.zeros_like(at[..., 0]), RoadDemand(o))
        torch.testing.assert_close(paths[0, right, -1], at[0, right, -1, 9])

    def test_occupied_reference_lane(self):
        """점등 없이 왼쪽 차로에 있고 기준 차로의 차가 나란하면 모든 후보가 왼쪽에 머문다. 비면 돌아온다. 점등하면 나란한 차만 기다린다.
        [구성요소 시험](../../docs/requirements.md#req-ets-gap)
        [현재 차로 유지](traj/cruise.py)
        """
        from traj import v3, v4
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[0, :, 0] = torch.arange(-30., 261.)
        ref[..., 1], ref[..., 2], ref[..., 3], ref[..., 4] = -4.5, 1., 0., ref[..., 0]
        ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 14], ref[..., 15] = 4.5, 4.5, 0., 1., 50/3.6
        o["corridor_meta"][:, 1], o["corridor_meta"][:, 5] = 80., 0.
        o["ego_hist"][:, -1, 3:5] = torch.tensor([13.1, 0.])
        o["ego_hist"][:, -1, 8] = 0.
        o["agents"].zero_()
        # The vehicle alongside in the Erfurt collision, one second before the move.
        o["agents"][0, 0, -1, :7] = torch.tensor([.7, -4.5, 1., 0., 12.8, 0., 1.])
        o["agent_attr"][0, 0, :2] = torch.tensor([4.5, 2.])

        def ends(proposal):
            at = ref[:, None, 30:38].expand(-1, v3.K, -1, -1)
            return proposal.lateral_profile(ref, at, torch.zeros_like(at[..., 0]), RoadDemand(o))[0][0, :, -1]
        for proposal in (v3.Proposal(), v4.RoadIntentProposal()):
            self.assertGreater(float(ends(proposal).amin()), 4.5/2+1.275)
            o["ego_hist"][:, -1, 8] = 1.
            self.assertGreater(float(ends(proposal).amin()), 4.5/2+1.275)
            # 5 m 앞서 간격은 부족하지만 나란하지 않은 차.
            o["agents"][0, 0, -1, 0] = 12.
            self.assertLess(float(ends(proposal).amin()), 1.)
            o["ego_hist"][:, -1, 8] = 0.
            self.assertGreater(float(ends(proposal).amin()), 4.5/2+1.275)
            o["agents"][0, 0, -1, 0] = .7
            o["agents"][0, 0, -1, 6] = 0.
            self.assertLess(float(ends(proposal).amin()), 1.)
            o["agents"][0, 0, -1, 6] = 1.

    def test_early_required_change(self):
        """제한 60 km/h 도로에서 출구 639 m 전의 빈 옆 차로를 요청하고, 간격을 기다리는 동안 점등을 유지한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-progress)
        [출구 접근](traj/cruise.py)
        """
        from traj.cruise import RoadDemand, required_lanes
        from traj.v3_driver import lane_signals
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 15] = 4.5, 4.5, 0., 60/3.6
        o["cruise"] = torch.tensor([[18.1]*7 + [60/3.6, 1.3, 0.]])
        o["ego_hist"][:, -1, 3:5] = torch.tensor([26/3.6, 0.])
        free = RoadDemand(o)
        # The recorded approach on December 22, one lane to the left.
        o["corridor_meta"][:, 5:7] = torch.tensor([-1., 639.])
        early = RoadDemand(o)
        self.assertEqual(float(early.change), -1.)
        self.assertEqual(float(early.request), float(free.request))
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

    def test_exit_distances_match_the_map_flags(self):
        """차로를 옮기기 시작하는 거리와 옆 차로의 경로 표시가 같은 값을 쓴다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj import cruise
        header = Path(__file__).parents[2]/"ros2/src/ets2_autonomy/src/planning/neural_scene.hpp"
        text = header.read_text(encoding="utf-8")
        self.assertIn(f"exit_lane_s={cruise.EXIT_LANE_S:g},exit_far_m={cruise.EXIT_FAR_M:g},pass_s={cruise.PASS_S:g}", text)

    def test_pass_needs_a_better_lane(self):
        """앞차가 같은 속도로 더 가까이 가는 옆 차로로는 추월하지 않고, 앞이 더 트인 차로로는 추월한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 15] = 4.5, 4.5, 0., 80/3.6
        o["ego_hist"][:, -1, 3:5] = torch.tensor([53/3.6, 0.])
        o["corridor_meta"][:, 1], o["corridor_meta"][:, 5] = 1e4, 0.
        o["agents"].zero_()
        o["agent_attr"][0, :2, :2] = torch.tensor([4.5, 2.])

        def left(own, beside):
            for i, (x, y) in enumerate(((own, 0.), (beside, 4.5))):
                o["agents"][0, i, -1, :7] = torch.tensor([x, y, 1., 0., 45/3.6, 0., 1.])
            demand = RoadDemand(o)
            self.assertTrue(bool(demand.passing))
            return bool(demand.allows_lane(torch.ones(1, 1, 1)))

        self.assertFalse(left(60., 26.))
        self.assertTrue(left(26., 60.))
        # 출구 1,333 m 전, 오른쪽으로 한 차로를 옮겨야 한다. 왼쪽으로 가면 두 차로가 된다.
        o["corridor_meta"][:, 5:7] = torch.tensor([1., 1333.])
        self.assertFalse(left(26., 60.))

    def test_passing_gap(self):
        """카셀에서 추월할 차로의 앞차가 더 가깝거나 뒤차가 접근하면 진입보다 현 차로를 선호한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-gap)
        [차로별 간격](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[..., 5], ref[..., 9], ref[..., 15] = 4.5, -4.5, 50/3.6
        ref[..., 10:13] = torch.tensor([1., 0., 1.])
        o["ego_hist"][:, -1, 3:5] = torch.tensor([15.2, 0.])
        o["corridor_meta"][:, 1], o["corridor_meta"][:, 5] = 1e4, 0.
        o["agents"].zero_()
        o["agents"][0, 0, -1, :7] = torch.tensor([74., 0., 1., 0., 11.8, 0., 1.])
        o["agent_attr"][0, :2, :2] = torch.tensor([4.5, 2.])
        paths = torch.zeros(1, 2, 80, 4)
        paths[..., 0] = torch.arange(80)*1.52
        paths[0, 1, :, 1] = -4.5*(torch.arange(80)/30).clamp_max(1.)

        def passing(x, v):
            o["agents"][0, 1, -1, :7] = torch.tensor([x, -4.5, 1., 0., v, 0., 1.])
            demand = RoadDemand(o)
            rank = demand.prefer(o, torch.ones(1, 2), paths, torch.zeros(1, 2, 80, 2),
                                 torch.zeros(1, 2, 18), torch.zeros(1, 2))
            return bool(rank[0, 1] > rank[0, 0])

        self.assertTrue(passing(50., 12.7))
        self.assertFalse(passing(20.5, 12.7))
        self.assertFalse(passing(-19., 23.))
        self.assertTrue(passing(-28., 10.))

    def test_lane_change_waits_for_vehicle_beside(self):
        """대기열에서 왼쪽 깜빡이를 켠 뒤에도 목표 차로에 나란한 차가 있으면 원래 차로에서 기다린다.
        [구성요소 시험](../../docs/requirements.md#req-ets-gap)
        [차로별 간격](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[..., 0], ref[..., 1], ref[..., 2], ref[..., 3] = ref[..., 4], 4.3, 1., 0.
        o["ego_hist"][:, -1, 3], o["ego_hist"][:, -1, 8] = 0., -1.
        o["rig_bodies"][:, 1:, 9] = 0.
        o["agents"].zero_()
        o["agent_attr"][0, 0, :2] = torch.tensor([4.22, 1.81])

        def held(x, v):
            o["agents"][0, 0, -1, :7] = torch.tensor([x, 4.3, 1., 0., v, 0., 1.])
            return RoadDemand(o).hold.item()

        # 스카니아의 차체는 뒤축 기준 -2.3~4.7 m이다.
        self.assertEqual(held(-2.4, .5), -1.)
        self.assertEqual(held(4., 3.), -1.)
        self.assertEqual(held(-12., .5), 0.)
        self.assertEqual(held(12., 3.), 0.)

    def test_stop_brakes_harder_for_side_contact(self):
        """전 후보 탈락 때 느린 정지로는 앞을 비스듬히 지나는 차에 닿으면 세게 멈춘다.
        [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
        [비상 정지](traj/v3_driver.py)
        """
        from traj.v3_driver import _emergency_stop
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
        [측면 추월](traj/cruise.py)
        """
        from traj import v3
        from traj.cruise import RoadDemand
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
            return v3.slow_contact(o, paths, RoadDemand(o))[0].tolist()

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
        self.assertTrue(v3.slow_contact(o, paths, RoadDemand(o)).item())
        before = -.2-.5*21.74/95
        o["agents"][0, 0, -2, 2:7] = torch.tensor([math.cos(before), math.sin(before), 21.7, 0., 1.])
        self.assertFalse(v3.slow_contact(o, paths, RoadDemand(o)).item())
        # Turning into the truck's lane instead stays a contact.
        o["agents"][0, 0, -2, 2:4] = torch.tensor([1., 0.])
        self.assertTrue(v3.slow_contact(o, paths, RoadDemand(o)).item())

    def test_tight_bend_at_standstill(self):
        """트레일러가 차로를 0.37 m 넘어야 지나는 모퉁이에서 앞이 비었으면 서 있지 않고 가장 적게 넘는 쪽으로 간다.
        [구성요소 시험](../../docs/requirements.md#req-ets-progress)
        [후보 선호](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
        ref = o["corridor"]
        ref[..., 5], ref[..., 8:10], ref[..., 14], ref[..., 15] = 4.5, 0., 1., 7.
        o["ego_hist"][:, -1, 3:5] = 0.
        o["agents"].zero_()
        # Standing, and two ways past the bend: 8.6 m in eight seconds.
        paths = torch.zeros(1, 3, 80, 4)
        paths[0, 1:, :, 0] = torch.arange(80)*8.6/79
        f, u = torch.zeros(1, 3, 18), torch.zeros(1, 3, 80, 2)
        f[0, :, 5] = torch.tensor([0., .37, .60])
        u[0, 1:, :, 1] = .5

        def pick(line, scores=(1., 1., 1.)):
            o["corridor_meta"][:, 1] = line
            return int(RoadDemand(o).prefer(o, torch.tensor([scores]), paths, u, f, torch.zeros(1, 3)).argmax())
        self.assertEqual(pick(1e4), 1)
        self.assertEqual(pick(1e4, (1., 0., 0.)), 0)
        # At a stop line the truck keeps standing.
        self.assertEqual(pick(.5), 0)

    def test_fork_entry(self):
        """나중에 열리는 출구는 이동 가능 구간에 맞춰 감속하고, 열린 뒤 첫 인접 차로를 선택한다.
        [구성요소 시험](../../docs/requirements.md#req-ets-progress)
        [출구 접근](traj/cruise.py)
        """
        from traj.cruise import RoadDemand
        scene = warm_scenes()[0]
        o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
        ref = o["corridor"]
        ref[..., 5], ref[..., 8:10], ref[..., 14], ref[..., 15] = 4.5, 0., 1., 22.
        o["ego_hist"][:, -1, 3:5] = torch.tensor([21., 0.])
        o["corridor_meta"][:, 5:7] = torch.tensor([1., 120.])
        paths = torch.zeros(1, 3, 80, 4)
        paths[..., 0] = torch.arange(80)
        paths[0, 1, :, 1], paths[0, 2, :, 1] = -4.5, 4.5
        u = torch.zeros(1, 3, 80, 2)
        f = torch.zeros(1, 3, 18)
        scores = torch.ones(1, 3)
        def pick():
            demand = RoadDemand(o)
            self.assertLess(float(demand.request), 0.)
            return demand.prefer(o, scores, paths, u, f, torch.zeros_like(scores))

        ref[:, 50:, 9] = -4.5
        self.assertEqual(int(pick().argmax()), 0)
        ref[:, 30:, 9] = -4.5
        self.assertEqual(int(pick().argmax()), 1)
        # The truck was on the left of this reference while signalling
        # right. Settle on it before pursuing a second lane.
        o["ego_hist"][0, -2, :2] = torch.tensor([-10., 2.])
        o["ego_hist"][0, -2, 9] = 1.
        o["ego_hist"][0, -1, 8] = 1.
        self.assertEqual(int(pick().argmax()), 0)
        o["ego_hist"][0, -1, 8] = 0.
        scores[0, 1] = 0.
        self.assertEqual(float(pick()[0, 1]), 0.)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA 필요")
    def test_coupled_cuda_trajectory(self):
        """곡선과 정지 장면에서 CUDA 추론이 학습용 추종기의 조향과 두 관절각을 유지한다."""
        from traj import v3, v4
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
            for cls in (v3.Proposal, v4.IntentProposal):
                model = cls().cuda().eval()
                enc = torch.randn(3, 8, v3.D, device="cuda"), torch.ones(3, 8, device="cuda", dtype=torch.bool)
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

    @unittest.skipUnless(torch.cuda.is_available() and CHECKPOINT.is_file(), "CUDA와 Stage 5A 가중치가 필요합니다.")
    def test_high_speed_horizon(self):
        """고속 진입 때 관측 끝만 부족하면 감속하고 정지선, 접촉, 경계 침범에는 강하게 제동한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        scene = warm_scenes()[0]
        scene["ego"].update(v=41.57, trailer=None, speed_limit=20., set_speed=20., steer=0.)
        engine = V3Driver(CHECKPOINT, hybrid=True)
        obs = observe(scene)[0]
        obs["corridor_meta"][1:3] = 10000.
        choice, _, _, controls, _ = engine.infer(obs)
        self.assertGreaterEqual(choice, 0)
        self.assertTrue(-4 < controls[0, 1] < 0)
        for case in (dict(stop=dict(reason=1, distance_m=60.)),
                     dict(objects=[[10., 0., 0., 0., 4., 2., 0., 0, 77]]), {}):
            with self.subTest(case=case):
                o = observe(dict(scene, **case))[0]
                if not case:
                    o["corridor"][:, 6:8] = [.5, -.5]
                command = engine.infer(o)[3][:, 1]
                # Nothing to hit within the braking distance, so the brake may take half a second to build.
                self.assertTrue((command[0 if case else 4:] == -4.).all())
                self.assertLess(command[0], 0.)

    @unittest.skipUnless(torch.cuda.is_available() and CHECKPOINT.is_file(), "CUDA와 Stage 5A 가중치가 필요합니다.")
    def test_stop_and_padding(self):
        """채워진 배치와 패딩 배치에서 정지차가 있는 행만 제동하고 나머지 행의 판단을 유지한다.
        [통합 시험](../../docs/requirements.md#req-ets-trajectory)
        """
        scene = warm_scenes()[0]
        scene["ego"].update(v=5.3/3.6, trailer=None, steer=.015, size=dict(front_m=4.658, rear_m=2.295, width_m=2.5))
        blocked = dict(scene, objects=[[7.30, -.2, 0., 0., 4.27, 1.78, 0., 0, 77]])
        # 같은 워커에서 분기 모드를 바꿨다가 돌아올 때도 원래 그래프의 제동 결과를 읽는다.
        engine = V3Driver(CHECKPOINT, batch_size=16, hybrid=True)
        for hybrid in (True, False, True):
            engine.select_mode(hybrid)
            for n in (16, 3):
                for i in range(n):
                    observe(blocked if i % 2 == 0 else scene, buffer=engine.rows[i])
                    engine.state[i] = scene["ego"]["v"], .015, 0, 0, 1
                actions = engine.replay(n)
                self.assertEqual(len(actions.choice), n)
                self.assertFalse(actions.all_zero[1::2].any())
                self.assertFalse(actions.zero_mask[1::2].any())
                if hybrid:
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
