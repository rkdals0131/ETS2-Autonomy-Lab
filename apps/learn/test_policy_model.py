"""연속 제어와 주변차 예측의 공용 계약.

검증 수준: 구성요소 시험
[녹화](bev/bag_scene.py) [장면](traj/policy_data.py) [공동 학습](traj/policy_train.py) [보정](traj/reliability.py)
[주행](traj/policy_model.py) [교사](traj/branch_teacher.py) [빈 도로](traj/branch_collect.py) [계획](../sim/python/closed_loop.py) [배치 평가](../sim/python/vec_eval.py) [분기](traj/branching.py)
[회랑](sim_world/road.py) [패커](../../ros2/src/ets2_autonomy/src/planning/sim_world.hpp)
"""
import numpy as np
import torch

from sim_world.dynamics import warm_scenes
from traj import motion_model, policy_model, policy_data, reliability
from traj.observation import observe
from traj.policy_train import gradients
from traj.branching import DistancePlan


def test_junction_taper():
    """교차로 끝이 격자 반올림 경계를 지나도 바깥 폭이 한 번에 3m 줄지 않는다.
    [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
    """
    def edge(x):
        scene = dict(warm_scenes()[0], route=[[0., 0.], [100., 0.]],
                     lanes=[dict(pts=[[0., 0.], [x, 0.]], kind="junction", width_m=4.5),
                            dict(pts=[[x, 0.], [100., 0.]], kind="road", width_m=4.5)])
        return observe(scene)[0]["corridor"][30:55, 6]
    a, b = edge(10.49), edge(10.51)
    assert np.max(np.abs(a-b)) < .05
    assert a[5] == 5.25 and a[-1] == 2.25
    assert np.all(np.diff(a[:6]) >= 0) and np.all(np.diff(a[5:]) <= 0)
    assert np.abs(np.diff(a)).max() < 1.5


def test_distance_plan():
    """차량이 늦게 출발하면 조향 해제도 늦추되 제동 시각은 지킨다.
    [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
    """
    path = np.zeros((8, 4))
    path[:, 0] = np.arange(1, 9)
    plan = DistancePlan([0., 0., 0.], path, np.column_stack((np.arange(8)/10., -np.arange(8))), 50.)
    local, u = plan.remaining([1.1, 0., 0.], 51.1, 5)
    np.testing.assert_allclose(u[0], [.1, -5.])
    np.testing.assert_allclose(local[0, 0], .9)


def test_continuous_and_gradient():
    """계획 점수가 의도 확률과 관절 제어를 거쳐 인코더 및 가치 헤드까지 미분된다."""
    torch.manual_seed(421)
    scene = next(x for x in warm_scenes() if x["objects"])
    o = {k: torch.from_numpy(v)[None] for k, v in observe(scene)[0].items()}
    model = policy_model.PolicyModel()
    r = model(o)
    assert r["controls"].shape == (1, 16, 80, 2)
    assert r["future"].shape == (1, 16, 12, 4, 16, 6)
    assert (r["future"][..., 0, :, 2:4] == 0).all()
    assert r["controls"][..., 0].abs().max() <= motion_model.P.STEER_RATE_MAX
    policy = model.proposal.distribution(r["knots"], torch.zeros(2))
    sample = policy.sample()
    assert model.proposal.decode(sample).shape == r["controls"].shape
    assert torch.isfinite(policy.log_prob(sample)).all()
    r["scores"].sum().backward()
    for norm in gradients(model).values():
        assert np.isfinite(norm) and norm > 0


def test_launch():
    """정지 출발의 클러치 지연은 감속 요구와 순항 중인 차의 가속에 적용하지 않는다."""
    o = {k: torch.from_numpy(v)[None] for k, v in observe(warm_scenes()[0])[0].items()}
    u = torch.zeros(1, 2, 80, 2)
    u[:, 0, :, 1], u[:, 1, :, 1] = 1., -2.
    for speed in (0., 8.):
        o["ego_hist"][0, -1, 3:5] = torch.tensor([speed, 0.])
        pred = policy_model.rollout(o, u)[0]
        old = motion_model.rollout(o, u)[0]
        torch.testing.assert_close(pred[:, 1], old[:, 1])
        if speed:
            torch.testing.assert_close(pred, old)
        else:
            assert pred[0, 0, 9, 3] < old[0, 0, 9, 3]


def test_truth_and_reliability():
    """미래 8초의 정답은 차량 ID로 연결되고 입력과 분리되며 정차와 이동의 보정 오차를 별도로 센다."""
    scene = dict(warm_scenes()[0], objects=[[12., 4., 0., 0., 4., 2., 0., 0, 11]],
                 future=[[i/10., i, 0., 0., 1.] for i in range(1, 81)],
                 objects_future={"11": [[8., 12., 0., 0., 1.]]})
    x = policy_data.example(scene, [])
    assert x["valid"].sum() == 1 and x["valid"][0, 15]
    np.testing.assert_array_equal(x["truth"][0, 15], [12., 0.])
    assert x["agents"][0, -1, 1] == 4.
    rows = (torch.tensor([True, False]), torch.zeros(2, 2), torch.tensor([[True, False], [False, False]]),
            torch.tensor([True, False]))
    result = reliability.reliability(rows, [1., 1.])
    assert result["stopped"]["total"]["brier"] == .25
    assert result["moving"]["total"]["brier"] == 0.



def test_graph_tiles():
    """부분 배치와 모드 전환에서도 슬롯별 선택, 후보 제어와 진단 텐서가 단일 그래프와 일치한다."""
    from traj.policy_driver import PolicyDriver

    torch.manual_seed(421)
    model = policy_model.PolicyModel()
    model.proposal.enable_local_steering()
    model.proposal.enable_local_accel()
    single = PolicyDriver(model, batch_size=8)
    batch = PolicyDriver(model, batch_size=32)
    examples = warm_scenes()
    for i in range(29):
        scene = dict(examples[i % len(examples)])
        scene["ego"] = dict(scene["ego"], v=1.+i*.3)
        observe(scene, buffer=batch.rows[i])
        batch.state[i] = scene["ego"]["v"], 0., 0., 0., 1.
    for safety_limits in (False, True, False):
        single.select_mode(safety_limits)
        batch.select_mode(safety_limits)
        actual = batch.replay(29)
        for i in range(0, 29, 8):
            n = min(29-i, 8)
            single.rows[:n] = batch.rows[i:i+n]
            single.state[:n] = batch.state[i:i+n]
            expected = single.replay(n)
            for key in ("choice", "scores", "controls", "commands", "lever", "intent", "zero_mask"):
                np.testing.assert_allclose(getattr(actual, key)[i:i+n], getattr(expected, key))
            torch.testing.assert_close(batch.result["paths"][i:i+n], single.result["paths"][:n])


def test_trajectory_adapter_limits():
    """같은 TrajectoryModel 도로 특징을 가진 두 회랑에서도 안전 제한는 현재 모서리 초과에 맞춰 상한을 적용한다.
    [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
    """
    from traj.policy_driver import TrajectoryAdapter

    model = TrajectoryAdapter().eval()
    scene = dict(warm_scenes()[0], route=[[0., 0.], [200., 0.]], lanes=[])
    o = {k: torch.from_numpy(x)[None].repeat(2, *([1]*x.ndim)) for k, x in observe(scene)[0].items()}
    c = o["corridor"]
    c[..., 5] = 2.
    c[..., 8:10] = 0.
    c[0, :, 6:8] = torch.tensor([1., -1.])
    c[1, :, 6:8] = torch.tensor([2., -2.])
    with torch.inference_mode():
        raw = model(o)
        safety_limits = model(o, safety_limits=True)
    torch.testing.assert_close(raw["scores"][0], raw["scores"][1])
    edge = raw["features"][..., 5]
    assert (edge[0] > edge[1]).any()
    assert (safety_limits["heads"][..., 1] <= torch.where(edge > .05, (-3*edge).exp(), 1.)).all()

def test_sparse_history():
    """저장 간격과 관계없이 같은 시각의 차체·주변차 이력과 도로 관측이 같다."""
    from types import SimpleNamespace
    from bev.bag_scene import Converter

    class Drive(Converter):
        def __init__(self):
            self.bag = SimpleNamespace(pose=np.array([[0.], [30.]]), received={i*.5: i*.5 for i in range(80)})
            self.lane_streams = {}
            self.route_stream = self.scene_stream = SimpleNamespace(advance=lambda *args: None)
            self.object_horizon = 8.

        def prefetch(self, g):
            pass

        def traffic(self, g):
            return {"stamp": g*.5}

        def pose_ok(self, a, b):
            return True

        def sample(self, g, t, *args):
            return dict(warm_scenes()[0], t=t, stamp_s=t, pose=[t, 0., 0.],
                        objects=[[12., 4., 0., 1., 4., 2., 0., 0, 11]],
                        objects_future={}, future=np.zeros((80, 5)))

    dense = dict(policy_data.examples(Drive(), 1))[16]
    sparse = dict(policy_data.examples(Drive(), 16))[16]
    assert sparse["ego_hist"][:4, 9].all() and sparse["agents"][0, :4, 6].all()
    for key in dense:
        np.testing.assert_array_equal(dense[key], sparse[key])


def test_unapproved_recording():
    """허용 목록에 섞인 제외 녹화, 평가 지도 및 다른 루트의 동명 녹화를 거부한다."""
    import pytest
    root = policy_data.RECORDINGS
    name = min(policy_data.APPROVED)
    for bad in (root/"20261218-061458-8b6a6427", root/"s56-lyon", root.parent/name):
        with pytest.raises(ValueError):
            policy_data.recordings([root/name, bad])


def test_prior_motion_and_empty():
    """잔차가 0이면 현재 속도를 유지한다. 미래 없이 prior를 재현하고 빈 도로에서는 예측을 생략한다."""
    from unittest.mock import patch
    scene = dict(warm_scenes()[0], objects=[[12., 4., 0., 6., 4., 2., 0., 0, 11]])
    o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
    model = policy_model.PolicyModel().eval()
    torch.nn.init.zeros_(model.world.motion[-1].weight)
    enc, ids = model.encoder(o), torch.tensor([[0]])
    future, prior, _ = model.world(o, enc, ids, None)
    _, both, _ = model.world(o, enc, ids, torch.randn(1, 1, 16, 4))
    torch.testing.assert_close(prior[:, 0], both[:, -1])
    torch.testing.assert_close(future[0, 0, 0, 1:, -1, 0], torch.full((3,), 60.))
    assert (future.diff(dim=-2)[..., 4:] > 0).all()
    with patch.object(model.world, "forward", side_effect=AssertionError):
        assert "future" not in model(o, empty=True)


def test_measured_labels_and_coverage():
    """실측 충돌·적색 위반은 예측과 무관하게 탈락한다. 긴 탈락 경로가 통과 해의 진행을 낮추지 않는다."""
    from traj.policy_train import coverage_loss, labels
    passed = torch.tensor([[True, True, False, False]])
    city = dict(passed=passed, distance=torch.tensor([[5., 10., 80., 20.]]),
                measured=torch.zeros(1, 4), emergencies=torch.zeros(1, 4),
                collisions=torch.tensor([[0, 0, 1, 0]]), red=torch.tensor([[0, 0, 0, 1]]))
    safety, quality = labels(city, torch.zeros(1, 4, 16))
    assert safety[0, 2, 0] == 0 and safety[0, 3, 2] == 0
    assert quality[0, 1, 0] == 1
    u = torch.zeros(1, 4, 1, 2, requires_grad=True)
    targets = torch.zeros_like(u)
    targets[0, :, 0, 0] = torch.tensor([.1, -.1, .3, .4])
    coverage_loss(u, targets, passed).backward()
    assert u.grad.count_nonzero() == 2 and u.grad.sum() == 0


def test_forecast_supervises_both_distributions():
    """실제 자차 계획을 뺀 예측도 같은 우도를 학습하고 두 분포 모두 기울기를 받는다."""
    from traj.policy_train import actor_batch, forecast_loss
    scene = dict(warm_scenes()[0], objects=[[12., 4., 0., 6., 4., 2., 0., 0, 11]],
                 objects_future={"11": [[.5, 15., 4.]]}, future=np.ones((80, 5)))
    data = {k: torch.from_numpy(x)[None] for k, x in policy_data.example(scene, []).items()}
    model = policy_model.PolicyModel().eval()
    captured = []

    def retain(module, args, out):
        out[1].retain_grad()
        captured.append(out[1])

    with model.world.register_forward_hook(retain):
        forecast_loss(model, data).backward()
    logits, = captured
    assert (logits.grad.abs().sum((0, 2, 3)) > 0).all()
    del data["condition"]
    prior = actor_batch(model, data, conditional=False)[1]
    torch.testing.assert_close(prior[:, 0], logits[:, -1])


def test_teacher_moving_contact():
    """등속으로 접근하는 5m/s 차량은 정지한 자차와 충돌하고 반대 방향으로 멀어지면 통과한다."""
    from traj.branch_teacher import traffic_features
    for heading, hit in ((np.pi, True), (0., False)):
        scene = dict(warm_scenes()[0], objects=[[16., 0., heading, 5., 4., 2., 0., 0, 11]])
        o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
        o["ego_hist"][:, -1, 3:5] = 0.
        u = torch.zeros(1, 16, 80, 2)
        paths, _ = policy_model.rollout(o, u)
        assert (traffic_features(o, paths, u)[..., 0] == float(hit)).all()


def test_fixed_calibration_split():
    """부분 재변환에서도 보정용·최종 평가용 녹화가 학습에 섞이지 않는다."""
    paths = [policy_data.RECORDINGS/name for name in sorted(policy_data.APPROVED)]
    full = policy_data.split(reversed(paths))
    assert full["holdout"] == paths[-5:]
    for role, rows in full.items():
        assert rows and policy_data.split(rows)[role] == rows
    assert sum(map(len, full.values())) == len(set().union(*full.values())) == len(paths)


def test_no_harm_temperature():
    """보정 분할에서 진입을 완벽하게 구별하면 확신을 높이고 오판과 상쇄될 때는 그대로 둔다."""
    logits = torch.tensor([[0., 1.], [0., -1.]])
    hits = torch.tensor([[False, True], [False, True]])
    rows = (torch.ones(2, dtype=torch.bool), logits, hits, torch.tensor([True, False]))
    assert reliability.fit_temperature(rows)[0] < 1.
    rows = (rows[0], logits*0, hits, rows[-1])
    assert reliability.fit_temperature(rows) == [1., 1.]


def test_zero_goal_and_long_return():
    """모든 후보가 충돌하면 진행은 0이다. 같은 진행에서도 장기 결과와 승차감이 좋은 후보를 우선한다."""
    from traj.policy_train import labels, ranking
    city = dict(passed=torch.tensor([[False, False]]), distance=torch.tensor([[5., 6.]]),
                measured=torch.zeros(1, 2), emergencies=torch.zeros(1, 2),
                collisions=torch.ones(1, 2), red=torch.zeros(1, 2))
    _, quality = labels(city, torch.zeros(1, 2, 16))
    assert not quality[..., 0].any()
    city.update(returns=torch.tensor([[[.9, .7], [.3, .1]]]), return_valid=torch.ones(1, 2, 2, dtype=torch.bool))
    scores = torch.zeros(1, 2, requires_grad=True)
    quality[0, 0, 1] = 1.
    quality[0, 1, 1] = .8
    value, preference = ranking(scores, torch.ones(1, 2, 4), quality, city, torch.tensor([[.8, .2]]))
    torch.testing.assert_close(value, torch.tensor(0.))
    preference.backward()
    assert scores.grad[0, 0] < 0 < scores.grad[0, 1]
    city["return_valid"][0, 1, 1] = False
    assert ranking(scores, torch.ones(1, 2, 4), quality, city, scores)[1] == 0.


def test_planner_selection():
    """허용 범위 안에서는 플래너 손실로 고르고 World가 크게 나빠지면 후보에서 뺀다."""
    from traj.policy_train import selection
    rows = [dict(holdout_nll=nll, val_planner=loss) for nll, loss in ((1., 3.), (1.05, 2.), (1.051, 1.))]
    assert min(rows, key=lambda row: selection(row, 1.)) is rows[1]


def test_control_scale_and_launch_weight():
    """같은 비율의 조향·가속·감속 오차는 같고 첫 1초의 비용은 세 배다."""
    from traj.policy_train import coverage_loss

    def loss(channel, value, i):
        u = torch.zeros(1, 1, 80, 2)
        u[0, 0, i, channel] = value
        return coverage_loss(u, torch.zeros_like(u), torch.ones(1, 1, dtype=torch.bool))

    steer = loss(0, policy_model.P.STEER_RATE_MAX, 0)
    torch.testing.assert_close(steer, loss(1, policy_model.CFG.accel_max, 9))
    torch.testing.assert_close(steer, 3*loss(1, policy_model.CFG.accel_min, 10))


def test_teacher_route_seeds():
    """빈 직선에서 출발과 제동을 함께 만들고 좌우로 휜 회랑에서 반대 방향으로 조향한다."""
    from traj.branch_teacher import route_seeds
    scene = warm_scenes()[0]
    obs = observe(dict(scene, ego=dict(scene["ego"], v=0., a=0., steer=0.)))[0]
    u = route_seeds(obs)
    assert (u[:, :5, 1].mean(1) > .3).sum() > len(u)//2
    assert (u[:, :5, 1].mean(1) < 0).any()
    for sign in (-1, 1):
        c = obs["corridor"]
        c[:, 1] = sign*.005*c[:, 4]**2
        assert sign*route_seeds(obs)[0, :5, 0].sum() > 0


def test_path_supervision():
    """다른 제어가 같아도 1·3·5·8초의 위치·속도 오차를 학습하고 각도 한 바퀴는 같은 방향이다."""
    from traj.policy_train import coverage_loss
    controls = torch.zeros(1, 1, 80, 2)
    passed = torch.ones(1, 1, dtype=torch.bool)
    target = torch.zeros(1, 1, 80, 4)
    path = target.clone()
    path[..., 2] = 2*torch.pi
    assert coverage_loss(controls, controls, passed, path, target) < 1e-10
    path[:, :, [9, 29, 49, 79], :] += .1
    path.requires_grad_()
    coverage_loss(controls, controls, passed, path, target).backward()
    assert (path.grad[:, :, [9, 29, 49, 79], :] > 0).all()


def test_local_control_projection():
    """같은 속도에서 도로를 좌우 반사하면 조향 입력만 반전되고, 속도 상한이 바뀌면 가속 입력이 달라진다."""
    scene = observe(warm_scenes()[0])[0]
    o = {k: torch.from_numpy(v)[None] for k, v in scene.items()}
    o["corridor"][:, :, 1] += 1
    o["ego_hist"][:, -1, 3] = 8
    o["ego_hist"][:, -1, 6] = .03
    model = policy_model.ControlProposal
    side, speed = model.lateral_features(o), model.speed_features(o)
    o["corridor"][:, :, 1].neg_()
    o["ego_hist"][:, -1, 6].neg_()
    torch.testing.assert_close(-side, model.lateral_features(o))
    torch.testing.assert_close(speed, model.speed_features(o))
    o["corridor"][:, :, 15] = 3
    assert not torch.equal(speed, model.speed_features(o))


def test_expert_and_safe_stop():
    """출발 가능한 도로에서 안전하게 정지만 한 후보는 순위 학습에 남기고 증류에서 제외한다."""
    from traj.branch_collect import expert_targets
    from traj.policy_train import coverage_loss, ranking
    u = np.zeros((3, 80, 2), np.float32)
    u[:, :, 1] = np.array([1., -1., 1.2])[:, None]
    row = dict(passed=np.array([True, True, False]), distance=np.array([18., 0., 25.]),
               controls=u, speed_error=np.array([3., 10., 2.]), final_offset=np.zeros(3), stop_error=np.zeros(3))
    mask = torch.from_numpy(expert_targets(row, "start"))[None]
    assert mask.tolist() == [[True, False, False]]
    proposed = torch.zeros(1, 3, 80, 2, requires_grad=True)
    coverage_loss(proposed, torch.from_numpy(u)[None], mask).backward()
    assert proposed.grad[..., 1].sum() < 0 and (proposed.grad.abs().sum((2, 3)) > 0).sum() == 1
    city = dict(passed=torch.from_numpy(row["passed"])[None], completed=torch.ones(1, 3, dtype=torch.bool))
    q = torch.ones(1, 3, 4)
    q[0, 1, 0] = 0
    scores = torch.zeros(1, 3, requires_grad=True)
    value, pref = ranking(scores, torch.ones_like(q), q, city, torch.rand_like(scores))
    pref.backward()
    assert value == 0 and scores.grad[0, 0] < scores.grad[0, 1] < scores.grad[0, 2]


def test_verified_braking_alternative():
    """A measured brake can retain its query, while a rejected brake must return to the expert."""
    from traj.policy_train import coverage_loss
    u = torch.zeros(1, policy_model.K, 80, 2)
    u[:, -1, :, 1] = -1.5
    expert = torch.zeros(1, policy_model.K, dtype=torch.bool)
    expert[:, 0] = True
    safe = expert.clone()
    safe[:, -1] = True
    paths = torch.zeros(1, policy_model.K, 80, 4)
    accepted = coverage_loss(u, u, expert, paths, paths, safe)
    rejected = coverage_loss(u, u, expert, paths, paths, expert)
    assert accepted < rejected
    order = torch.randperm(policy_model.K)
    permuted = coverage_loss(u, u[:, order], expert[:, order], paths, paths[:, order], safe[:, order])
    torch.testing.assert_close(permuted, accepted)


def test_intent_targets():
    """3초와 5초에 옆 차로 중심까지 이동하며, 선행차 감속에 반응하고 정지 요청을 유지한다."""
    proposal = policy_model.IntentProposal()
    o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
    ref = o["corridor"]
    ref[..., 0], ref[..., 1], ref[..., 2], ref[..., 3] = ref[..., 4], 0., 1., 0.
    ref[..., 8], ref[..., 9], ref[..., 15] = 3.5, -3.5, 20.
    residual = torch.zeros(1, policy_model.K, 8, 2)
    lateral, _ = proposal.lateral_profile(ref, ref[:, None, :8], residual[..., 0])
    for side in (-1, 1):
        shifts = side*lateral[0, proposal.side == side]
        assert shifts[:, 2].max() == 3.5 and shifts[:, 2].min() < 3.5
        assert (shifts[:, 4] == 3.5).all()
    o["ego_hist"][:, -1, 3] = 12.
    o["agents"].zero_()
    free = proposal.requests(o, residual)
    o["agents"][0, 0, -1, [0, 2, 4, 6]] = torch.tensor([30., 1., 6., 1.])
    following = proposal.requests(o, residual)
    assert (following < free).any()
    assert (following[:, -1] <= 0).all()


def test_anchor_outcome_order():
    """빈 도로에서 안전한 진행을 정지보다 우선하고, 좌우 출구 진입·적색 위반·제동 여유를 실측으로 구분한다.
    [구성요소 시험](../../docs/requirements.md#req-ets-progress)
    """
    from traj.policy_train import anchor_targets, anchor_balance
    ref = torch.zeros(3, 291, 16)
    ref[..., 0] = ref[..., 4] = torch.arange(-30, 261)
    ref[..., 2], ref[..., 5], ref[..., 8], ref[..., 9], ref[..., 15] = 1., 3.5, 3.5, -3.5, 10.
    meta = torch.zeros(3, 7)
    meta[:, 0], meta[:, 5], meta[:, 6] = 200., torch.tensor([-2., 2., 2.]), 160.
    xy = torch.zeros(3, 4, 80, 2)
    xy[:, :3, :, 0] = torch.arange(1, 81)
    xy[:, :2, :, 1] = -meta[:, 5:6, None].sign()*3.5
    zeros = torch.zeros(3, 4)
    city = dict(corridor=ref, corridor_meta=meta, actual_xy=xy, features=torch.zeros(3, 4, 18),
                ride=torch.zeros(3, 4, 4), collisions=zeros, measured=zeros, emergencies=zeros,
                completed=torch.ones_like(zeros, dtype=torch.bool), distance=xy[..., -1, 0],
                allowed_m=zeros+80., entered=xy[..., -1, 1] != 0, red=zeros.clone())
    city["red"][:, 1] = 1
    _, quality, score = anchor_targets(city)
    torch.testing.assert_close(quality[:, 0, 0], torch.ones(3))
    assert (score[:, 0] > score[:, 2]).all() and (score[:, 2] > score[:, 3]).all()
    assert (score[:, 1] < score[:, 3]).all()
    weights = anchor_balance(meta)
    torch.testing.assert_close(weights[0], weights[1:].sum())
    meta[:, 0] = 90
    assert (anchor_targets(city)[0][:, 0, 1] == 0).all()


def test_anchor_following_and_launch():
    """빈 도로의 추종 후보도 출발하며 실제 선행차가 가까우면 같은 후보가 감속한다."""
    proposal = policy_model.RoadIntentProposal()
    o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
    o["corridor"][..., 15] = 20
    o["corridor_meta"][:, :2] = 220
    o["agents"].zero_()
    residual = torch.zeros(1, policy_model.K, 8, 2)
    o["ego_hist"][:, -1, 3] = 0
    launch = proposal.requests(o, residual)
    o["ego_hist"][:, -1, 3] = 12
    free = proposal.requests(o, residual)
    o["agents"][0, 0, -1, [0, 2, 4, 6]] = torch.tensor([30., 1., 6., 1.])
    slow = proposal.requests(o, residual)
    follows = slow[..., 0] < free[..., 0]
    assert follows.any() and (slow[..., 0][follows] < 0).all()
    assert (launch[..., 0][follows] > 0).all()


def test_anchor_selection_uses_the_network():
    """속도 예고가 있는 배치에서도 제안한 제어를 유지하고 학습한 점수로 후보를 고른다.
    [구성요소 시험](../../docs/learning/60_rules_to_network.md#작업-순서와-크기)
    """
    model = policy_model.PolicyModel().eval()
    model.proposal = policy_model.RoadIntentProposal().eval()
    model.scorer = policy_model.AnchorScorer().eval()
    o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
    o["cruise"] = torch.tensor([[6.]*7 + [20., 1.3, -1.]])
    with torch.inference_mode():
        result = model(o, empty=True)
        _, paths, controls, _ = model.proposal(o, model.encoder(o))
        _, scores = model.scorer(model.scorer.inputs(o, paths, result["features"]))
    torch.testing.assert_close(result["controls"], controls)
    torch.testing.assert_close(result["scores"], scores)
    torch.testing.assert_close(result["traj"], motion_model.take(paths, scores.argmax(1)))


def test_anchor_signal_independence():
    """정지선 위험이 같은 두 후보의 신호 안전도는 가속·저크와 순위 학습으로 달라지지 않는다."""
    net = policy_model.AnchorScorer()
    x = torch.zeros(1, 2, 14)
    x[0, 1, 10:13] = torch.tensor([1., .3, 3.])
    x[0, 1, 4:7] = torch.tensor([.9, .5, .95])
    heads, scores = net(x)
    torch.testing.assert_close(heads[0, 0, 2], heads[0, 1, 2])
    (scores[0, 0]-scores[0, 1]).backward()
    assert net.safety_bias.grad is None and net.cost.grad is None
    assert net.mix.grad.abs().sum() > 0


def test_anchor_in_lane_clearance():
    """옆 차로가 없는 굽은 도로에서도 잔차가 한쪽으로 포화될 때 양쪽 차체 여유를 탐색한다."""
    proposal = policy_model.RoadIntentProposal()
    proposal.lane_spread = torch.tensor(.25)
    ref = torch.zeros(1, 291, 16)
    ref[..., 0] = ref[..., 4] = torch.arange(-30, 261)
    ref[..., 2], ref[..., 5] = 1., 3.5
    for bias in (-10., 10.):
        offsets, _ = proposal.lateral_profile(ref, ref[:, None, :8], torch.full((1, policy_model.K, 8), bias))
        terminal = offsets[0, :, -1]
        assert terminal.min() < 0 < terminal.max()
        assert terminal.abs().max() <= .35


def test_branch_return_retains_progress_and_violation_size():
    """같은 경계 위반에서도 전진을 구분하고 이탈량과 상대 급제동이 늘면 선호도를 낮춘다."""
    from traj.policy_train import branch_return
    ref = torch.zeros(1, 291, 16)
    ref[..., 0] = ref[..., 4] = torch.arange(-30, 261)
    ref[..., 2], ref[..., 5], ref[..., 15] = 1., 3.5, 10.
    meta = torch.zeros(1, 7)
    meta[:, 0] = 200.
    xy = torch.zeros(1, 4, 80, 2)
    xy[:, :3, :, 0] = torch.arange(1, 81)
    zeros = torch.zeros(1, 4)
    city = dict(corridor=ref, corridor_meta=meta, actual_xy=xy, features=torch.zeros(1, 4, 18),
                ride=torch.zeros(1, 4, 4), collisions=zeros, red=zeros, emergencies=zeros,
                measured=torch.tensor([[.06, .25, .06, .06]]), hard_brakes=torch.tensor([[0, 0, 1, 0]]),
                completed=torch.ones_like(zeros, dtype=torch.bool), entered=zeros.bool(), distance=xy[..., -1, 0],
                allowed_m=zeros+80., arrived=zeros, jerk_p95=zeros, prev_valid=torch.zeros(1, 16),
                prev_plan=torch.zeros(1, 16, 5))
    reward = branch_return(city)
    assert (reward[:, :1] > reward[:, 1:]).all()


def test_traffic_preference_gap():
    """위험 구간으로 제한한 선호 보정은 모든 후보에서 차간거리가 충분할 때 점수를 바꾸지 않는다."""
    net = policy_model.TrafficPreference()
    net.interaction_only = True
    with torch.no_grad():
        net.net[-1].bias[0] = 1.
    features = torch.zeros(2, 2, 18)
    features[..., 17] = 1.
    features[1, 1, 17] = .2
    shift, _ = net(features, torch.zeros(2, 2, 80, 6), torch.zeros(2, 16, 5), torch.ones(2, 16))
    assert not shift[0].any() and shift[1].abs().max() > 0


def test_empty_oracle_and_value():
    """예측 이탈과 적색 위반을 피하고 실제 가치 로짓이 바뀌어도 마일스톤 1 선택은 같다."""
    f = torch.zeros(1, 4, 18)
    f[0, :, 9] = torch.tensor([.1, .6, 1., 1.])
    f[0, 2, 5] = .051
    f[0, 3, 6] = 1.
    assert policy_model.oracle_scores(f).argmax(1).item() == 1
    f[..., 8] = .01
    assert 0 < policy_model.oracle_scores(f)[0, 1] < 1
    assert policy_model.oracle_scores(f)[0, 2:].count_nonzero() == 0
    f[..., 5] = .52
    assert not policy_model.predicted_safe(f).any()
    assert policy_model.oracle_scores(f).argmax(1).item() == 2
    assert policy_model.oracle_scores(f)[0, 3] == 0
    model = policy_model.PolicyModel().eval()
    assert model.scorer.value_weight.item() == 2.
    model.short_horizon = True
    o = {k: torch.from_numpy(x)[None] for k, x in observe(warm_scenes()[0])[0].items()}
    with torch.inference_mode():
        first = model(o, value_weight=0., empty=True)
        model.scorer.value_head[-1].bias.add_(10.)
        second = model(o, value_weight=0., empty=True)
    assert not torch.equal(first["heads"][..., 8], second["heads"][..., 8])
    torch.testing.assert_close(first["scores"], second["scores"])


def test_reuse_scene_without_policy_flags(tmp_path):
    """과거 안전 제한 계획에서 장면을 가져와도 새 모델과 룰베이스는 이전 채점 방식을 상속하지 않는다."""
    import json
    from types import SimpleNamespace
    import closed_loop
    import vec_eval

    old, out = tmp_path/"previous.json", tmp_path/"new.json"
    scene = dict(name="exit", policy="neural", args=["--seed", "71307"], neural_args="--safety-limits")
    old.write_text(json.dumps({"runs": [scene]}), encoding="utf8")
    model = tmp_path/"network.pt"
    model.touch()
    closed_loop.plan(SimpleNamespace(from_plan=old, out=out, policies=f"teacher,neural={model}",
                                     policy_sim_args="", dump=False, neural_args=""))
    teacher, network = json.loads(out.read_text(encoding="utf8"))["runs"]
    assert "--safety-limits" not in closed_loop.policy_command(network, tmp_path, "python")
    tasks = vec_eval.groups(SimpleNamespace(model=str(model), mode=None), [teacher])
    (checkpoint, safety_limits, _), = tasks
    assert checkpoint == model.resolve() and not safety_limits
    assert teacher["policy"] == "neural" and teacher["phase"] == 1



def test_oracle_evaluation_scope():
    """빈 도로용 Oracle은 교통이 있거나 안전 제한 또는 장기 가치가 켜진 계획에 적용하지 않는다."""
    from pathlib import Path
    from types import SimpleNamespace
    import pytest
    import vec_eval

    args = SimpleNamespace(physics_oracle=True, mode=None, model=Path(__file__).parent/"runs/checkpoints/0935031d2e22.pt")
    weight = "--value-weight 0"
    for sim, flags in (([], weight), (["--no-traffic"], "--safety-limits "+weight), (["--no-traffic"], "")):
        with pytest.raises(ValueError):
            vec_eval.groups(args, [dict(policy="neural", args=sim, neural_args=flags)])
    row = dict(policy="neural", args=["--no-traffic"], neural_args=weight)
    vec_eval.groups(args, [row])
    assert row["selection"] == "physics_oracle"
