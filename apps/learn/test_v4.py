"""연속 제어와 주변차 예측의 공용 계약.

검증 수준: 구성요소 시험
[녹화](bev/bag_scene.py) [장면](traj/v4_data.py) [공동 학습](traj/v4_train.py) [보정](traj/v4_reliability.py)
[주행](traj/v4.py) [교사](traj/v4_teacher.py) [분기](traj/v3_stage5_branches.py)
[회랑](mppi/road.py) [패커](../../ros2/src/ets2_autonomy/src/planning/mppi_world.hpp)
"""
import numpy as np
import torch

from mppi.planner import warm_scenes
from traj import v3, v4, v4_data, v4_reliability
from traj.v3_obs import observe
from traj.v4_train import gradients
from traj.v3_stage5_branches import DistancePlan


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
    model = v4.V4()
    r = model(o)
    assert r["controls"].shape == (1, 16, 80, 2)
    assert r["future"].shape == (1, 16, 12, 4, 16, 6)
    assert (r["future"][..., 0, :, 2:4] == 0).all()
    assert r["controls"][..., 0].abs().max() <= v3.P.STEER_RATE_MAX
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
        pred = v4.rollout(o, u)[0]
        old = v3.rollout(o, u)[0]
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
    x = v4_data.example(scene, [])
    assert x["valid"].sum() == 1 and x["valid"][0, 15]
    np.testing.assert_array_equal(x["truth"][0, 15], [12., 0.])
    assert x["agents"][0, -1, 1] == 4.
    rows = (torch.tensor([True, False]), torch.zeros(2, 2), torch.tensor([[True, False], [False, False]]),
            torch.tensor([True, False]))
    result = v4_reliability.reliability(rows, [1., 1.])
    assert result["stopped"]["total"]["brier"] == .25
    assert result["moving"]["total"]["brier"] == 0.



def test_graph_tiles():
    """부분 배치와 모드 전환에서도 슬롯별 선택, 후보 제어와 진단 텐서가 단일 그래프와 일치한다."""
    from traj.v3_driver import V3Driver

    torch.manual_seed(421)
    model = v4.V4()
    single = V3Driver(model, batch_size=8)
    batch = V3Driver(model, batch_size=32)
    examples = warm_scenes()
    for i in range(29):
        scene = dict(examples[i % len(examples)])
        scene["ego"] = dict(scene["ego"], v=1.+i*.3)
        observe(scene, buffer=batch.rows[i])
        batch.state[i] = scene["ego"]["v"], 0., 0., 0., 1.
    for hybrid in (False, True, False):
        single.select_mode(hybrid)
        batch.select_mode(hybrid)
        actual = batch.replay(29)
        for i in range(0, 29, 8):
            n = min(29-i, 8)
            single.rows[:n] = batch.rows[i:i+n]
            single.state[:n] = batch.state[i:i+n]
            expected = single.replay(n)
            for key in ("choice", "scores", "controls", "commands", "lever", "intent", "zero_mask"):
                np.testing.assert_allclose(getattr(actual, key)[i:i+n], getattr(expected, key))
            torch.testing.assert_close(batch.result["paths"][i:i+n], single.result["paths"][:n])


def test_frozen_v3_limits():
    """같은 V3 도로 특징을 가진 두 회랑에서도 Hybrid는 현재 모서리 초과에 맞춰 상한을 적용한다.
    [구성요소 시험](../../docs/requirements.md#req-ets-trajectory)
    """
    from traj.v3_driver import FrozenV3

    model = FrozenV3().eval()
    scene = dict(warm_scenes()[0], route=[[0., 0.], [200., 0.]], lanes=[])
    o = {k: torch.from_numpy(x)[None].repeat(2, *([1]*x.ndim)) for k, x in observe(scene)[0].items()}
    c = o["corridor"]
    c[..., 5] = 2.
    c[..., 8:10] = 0.
    c[0, :, 6:8] = torch.tensor([1., -1.])
    c[1, :, 6:8] = torch.tensor([2., -2.])
    with torch.inference_mode():
        raw = model(o)
        hybrid = model(o, hybrid=True)
    torch.testing.assert_close(raw["scores"][0], raw["scores"][1])
    edge = raw["features"][..., 5]
    assert (edge[0] > edge[1]).any()
    assert (hybrid["heads"][..., 1] <= torch.where(edge > .05, (-3*edge).exp(), 1.)).all()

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

    dense = dict(v4_data.examples(Drive(), 1))[16]
    sparse = dict(v4_data.examples(Drive(), 16))[16]
    assert sparse["ego_hist"][:4, 9].all() and sparse["agents"][0, :4, 6].all()
    for key in dense:
        np.testing.assert_array_equal(dense[key], sparse[key])


def test_unapproved_recording():
    """허용 목록에 섞인 제외 녹화, 평가 지도 및 다른 루트의 동명 녹화를 거부한다."""
    import pytest
    root = v4_data.RECORDINGS
    name = min(v4_data.APPROVED)
    for bad in (root/"20261218-061458-8b6a6427", root/"s56-lyon", root.parent/name):
        with pytest.raises(ValueError):
            v4_data.recordings([root/name, bad])


def test_prior_motion_and_empty():
    """잔차가 0이면 현재 속도를 유지한다. 미래 없이 prior를 재현하고 빈 도로에서는 예측을 생략한다."""
    from unittest.mock import patch
    scene = dict(warm_scenes()[0], objects=[[12., 4., 0., 6., 4., 2., 0., 0, 11]])
    o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
    model = v4.V4().eval()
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
    from traj.v4_train import coverage_loss, labels
    passed = torch.tensor([[True, True, False, False]])
    city = dict(passed=passed, distance=torch.tensor([[5., 10., 80., 20.]]),
                measured=torch.zeros(1, 4), emergencies=torch.zeros(1, 4),
                collisions=torch.tensor([[0, 0, 1, 0]]), red=torch.tensor([[0, 0, 0, 1]]))
    safety, quality = labels(city, torch.zeros(1, 4, 16))
    assert safety[0, 2, 0] == 0 and safety[0, 3, 2] == 0
    assert quality[0, 1, 0] == 1
    u = torch.zeros(1, 4, 1, requires_grad=True)
    coverage_loss(u, torch.tensor([[[1.], [-1.], [3.], [4.]]]), passed).backward()
    assert u.grad.count_nonzero() == 2 and u.grad.sum() == 0


def test_forecast_supervises_both_distributions():
    """실제 자차 계획을 뺀 예측도 같은 우도를 학습하고 두 분포 모두 기울기를 받는다."""
    from traj.v4_train import actor_batch, forecast_loss
    scene = dict(warm_scenes()[0], objects=[[12., 4., 0., 6., 4., 2., 0., 0, 11]],
                 objects_future={"11": [[.5, 15., 4.]]}, future=np.ones((80, 5)))
    data = {k: torch.from_numpy(x)[None] for k, x in v4_data.example(scene, []).items()}
    model = v4.V4().eval()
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
    from traj.v4_teacher import traffic_features
    for heading, hit in ((np.pi, True), (0., False)):
        scene = dict(warm_scenes()[0], objects=[[16., 0., heading, 5., 4., 2., 0., 0, 11]])
        o = {k: torch.from_numpy(x)[None] for k, x in observe(scene)[0].items()}
        o["ego_hist"][:, -1, 3:5] = 0.
        u = torch.zeros(1, 16, 80, 2)
        paths, _ = v4.rollout(o, u)
        assert (traffic_features(o, paths, u)[..., 0] == float(hit)).all()


def test_fixed_calibration_split():
    """부분 재변환에서도 보정용·최종 평가용 녹화가 학습에 섞이지 않는다."""
    paths = [v4_data.RECORDINGS/name for name in sorted(v4_data.APPROVED)]
    full = v4_data.split(reversed(paths))
    assert full["holdout"] == paths[-5:]
    for role, rows in full.items():
        assert rows and v4_data.split(rows)[role] == rows
    assert sum(map(len, full.values())) == len(set().union(*full.values())) == len(paths)


def test_no_harm_temperature():
    """보정 분할에서 진입을 완벽하게 구별하면 확신을 높이고 오판과 상쇄될 때는 그대로 둔다."""
    logits = torch.tensor([[0., 1.], [0., -1.]])
    hits = torch.tensor([[False, True], [False, True]])
    rows = (torch.ones(2, dtype=torch.bool), logits, hits, torch.tensor([True, False]))
    assert v4_reliability.fit_temperature(rows)[0] < 1.
    rows = (rows[0], logits*0, hits, rows[-1])
    assert v4_reliability.fit_temperature(rows) == [1., 1.]


def test_zero_goal_and_long_return():
    """모든 후보가 충돌하면 진행은 0이다. 같은 진행에서도 장기 결과와 승차감이 좋은 후보를 우선한다."""
    from traj.v4_train import labels, ranking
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
    from traj.v4_train import selection
    rows = [dict(holdout_nll=nll, val_planner=loss) for nll, loss in ((1., 3.), (1.05, 2.), (1.051, 1.))]
    assert min(rows, key=lambda row: selection(row, 1.)) is rows[1]
