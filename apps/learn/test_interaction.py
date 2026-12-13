"""Recording-time separation and coordinate invariants of traffic forecasting."""
import math
import unittest

import numpy as np
import torch

from bev.test_agents import straight_sample
from mppi.planner import Config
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
    def test_v2_preserves_tail_pose_and_future_plan_cannot_change_earlier_reaction(self):
        from traj.v2_data import GRID, INPUTS, observations
        from traj.v2 import Policy
        second = dict(c_m=1., l2_m=6., front_m=1., rear_m=9., half_width_m=1.2, hitch=-math.pi/2)
        first = dict(c_m=1., l2_m=8., front_m=1., rear_m=9., half_width_m=1.2, length_m=10., second=second)
        scene = dict(v=2, t=1., pose=[0., 0., 0.], route=[[-10., 0.], [200., 0.]],
                     ego=dict(v=5., trailer=first, hitch=math.pi/2),
                     objects=[[-20., 0., 0., 6., 4., 2., 0., 0, 1]])
        obs = observations(scene, [])
        np.testing.assert_allclose(obs["bodies"][2, :3], [-.5, .9, 0.], atol=1e-6)
        model = Policy().eval()
        inputs = {k: torch.as_tensor(obs[k])[None] for k in INPUTS}
        paths = torch.zeros(1, 2, GRID.steps, 4)
        paths[:, 1, 4:, 0] = 12.
        with torch.no_grad():
            _, _, _, shift = model.traffic(model.encode(inputs), inputs, paths)
        torch.testing.assert_close(shift[0, 0, :4], shift[0, 1, :4])

    def test_follower_cannot_react_to_a_later_change_of_plan(self):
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
        row = (5., 10., 9., 0, 20., 0., 0., 4.)
        track = {i: {7: row} for i in range(5)}
        self.assertEqual(len(list(matched(track))), 1)
        track[2] = {8: row}
        self.assertFalse(list(matched(track)))
