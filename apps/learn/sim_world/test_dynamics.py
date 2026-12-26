"""Road rig kinematics against C++, recorded motion and closed forms, and near-grid geometry.

검증 수준: 구성요소 시험  [차량 운동](dynamics.py) [near](near.py) [연결 차체](rig.py) [기준 자세](tools/rig_ref.cpp) [장면](scene.py)
"""
from __future__ import annotations

import json
import math
import pathlib
import unittest

import numpy as np
import torch

from sim_world import rig as R
from sim_world import scene as S
from sim_world.near import edt_sq

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[2]
DEG = math.pi / 180


def profile_input(profile: str, k: int):
    if profile == "forward_constant":
        return 1, 0.35
    if profile == "forward_sine":
        return 1, 0.6 * math.sin(2 * math.pi * k / 150.0)
    if profile == "reverse_sine":
        return -1, 0.08 * math.sin(2 * math.pi * k / 300.0)
    return (1 if (k // 50) % 2 == 0 else -1), 0.698 * math.sin(2 * math.pi * k / 100.0)


class Double(unittest.TestCase):
    def test_off_axis_second_hitch(self):
        # Straight tractor, first trailer at 30 degrees. At its axle the
        # longitudinal velocity is cos(30) and yaw rate is sin(30)/7.
        # An aligned second trailer initially rotates the other way because
        # its pin is 1.5 m behind that axle.
        """중심축에서 벗어난 두 번째 연결점의 굴절각 변화"""
        from sim_world import dynamics as P
        model = R.RigModel(trailer_wheelbase_m=7., second_offset_m=1.5, second_wheelbase_m=8.)
        start = torch.tensor([0., 0., 0., math.pi / 6, 0.])
        derivative = R.rig_derivative(start, 1, torch.tensor(0.), model, True)
        self.assertAlmostEqual(derivative[4].item(), .5 / 7 * (1 + 1.5 / 8))
        u = torch.zeros((1, 80, 2))
        states, *_ = P.rollout(P.Config(), model, start, torch.tensor([0., 2., 0.]), u, True)
        self.assertGreater(states[0, 0, 4], 0.)
        # First trailer follows a straight tractrix over 16 metres.
        self.assertAlmostEqual(states[0, -1, 3].item(), 2 * math.atan(math.tan(math.pi / 12) * math.exp(-16 / 7)), delta=.0001)
        self.assertGreater(states[0, -1, 4], states[0, -1, 3])


class AgainstCpp(unittest.TestCase):
    """rig_step against control::rig_step over 30 m: both models, trailer on and off, four profiles."""

    def test_rig_step_matches_cpp(self):
        """차축 상태와 트레일러 유무 및 조향 조건별 C++ 궤적과 비교"""
        ref = json.loads((HERE / "fixtures" / "rig_ref.json").read_text(encoding="utf-8"))
        expected = {(model, trailer, profile)
                    for model in ("raised", "lowered") for trailer in (True, False)
                    for profile in ("forward_constant", "forward_sine", "reverse_sine", "mixed_full_lock")}
        self.assertTrue(expected.issubset({(r["model"], r["trailer"], r["profile"]) for r in ref["runs"]}))
        for run in ref["runs"]:
            m = R.RigModel.named(run["model"])
            for dtype, tol_m, tol_deg in ((torch.float64, 1e-9, 1e-9), (torch.float32, 1e-3, 0.01)):
                s = torch.tensor(ref["start"], dtype=dtype)
                if not run["trailer"]:
                    s[3] = 0
                got = [s]
                for k in range(ref["steps"]):
                    d, delta = profile_input(run["profile"], k)
                    s = R.rig_step(s, d, delta, ref["step_m"], m, run["trailer"])
                    got.append(s)
                got = torch.stack(got[::ref["every"]]).double()
                want = torch.tensor(run["states"], dtype=torch.float64)
                pos = (got[:, :2] - want[:, :2]).norm(dim=1).max().item()
                ang = R.wrap(got[:, 2:] - want[:, 2:]).abs().max().item() / DEG
                with self.subTest(model=run["model"], trailer=run["trailer"], profile=run["profile"], dtype=str(dtype)):
                    self.assertLessEqual(pos, tol_m)
                    self.assertLessEqual(ang, tol_deg)


class AgainstRecord(unittest.TestCase):
    """Recorded steering and speed of the 12-08 reverse (tag axle lowered) end at the recorded hitch."""

    def test_replayed_hitch_within_3_deg(self):
        """기록된 굴절각과 재현 결과의 차이를 3도 이내로 제한"""
        f = json.loads((REPO / "tests" / "fixtures" / "yard_tag_lowered.json").read_text(encoding="utf-8"))["replay"]
        rows = f["rows_t_speed_applied"]
        m = R.RigModel.tag_axle_lowered()
        s = torch.tensor([0.0, 0.0, 0.0, f["hitch_start_rad"]], dtype=torch.float64)
        for a, b in zip(rows, rows[1:]):
            dt, v, u = b[0] - a[0], a[1], a[2]
            if abs(v) < 1e-6:
                continue
            s = R.rig_step(s, 1 if v > 0 else -1, m.front_per_unit * u, abs(v) * dt, m, True)
        self.assertLessEqual(abs(s[3].item() - f["hitch_end_rad"]), 3 * DEG)


class ClosedForms(unittest.TestCase):
    def test_straight_line_and_tractrix(self):
        # delta 0: P moves 10 m along yaw 0.3; the hitch obeys beta' = -sin(beta) / L2, so
        # tan(beta / 2) = tan(beta0 / 2) exp(-s / L2).
        """직선 주행 시 트랙터 이동과 트레일러의 추종 곡선"""
        m = R.RigModel()
        s = torch.tensor([1.0, 2.0, 0.3, 0.3], dtype=torch.float64)
        for _ in range(100):
            s = R.rig_step(s, 1, 0.0, 0.1, m, True)
        self.assertAlmostEqual(s[0].item(), 1 + 10 * math.cos(0.3), places=12)
        self.assertAlmostEqual(s[1].item(), 2 + 10 * math.sin(0.3), places=12)
        self.assertAlmostEqual(s[2].item(), 0.3, places=12)
        want = 2 * math.atan(math.tan(0.15) * math.exp(-10 / 7.937))
        self.assertAlmostEqual(s[3].item(), want, delta=1e-5)

    def test_constant_steer_circle(self):
        # P turns on R = L1(delta) / tan(delta) = (3.126 + 0.276 * 0.09) / tan(0.3) = 10.1858 m (raised);
        # base_link, 0.592 m ahead of P on the lowered model, on sqrt(R^2 + 0.592^2).
        """일정 조향각에서 정상 선회 반경 수렴"""
        for m, R_p in ((R.RigModel(), 10.1858), (R.RigModel.tag_axle_lowered(), (3.747 + 0.070 * 0.09) / math.tan(0.3))):
            s = torch.zeros(4, dtype=torch.float64)
            pts = []
            for _ in range(400):
                s = R.rig_step(s, 1, 0.3, 0.1, m, False)
                pts.append(R.base_pose(s, m)[:2])
            pts = torch.stack(pts)
            o = m.rear_point_behind_base_m
            centre = torch.tensor([0.0, R_p], dtype=torch.float64)
            r = (pts - centre).norm(dim=1)
            self.assertLess((r - math.hypot(R_p, o)).abs().max().item(), 1e-3)

    def test_steady_hitch(self):
        # Long forward turn at delta 0.2: sin b = k1 (L2 + c cos b), k1 = tan(0.2) / (3.126 + 0.276 * 0.04).
        """정상 선회 시 굴절각의 평형값 확인"""
        m = R.RigModel()
        k1 = math.tan(0.2) / (3.126 + 0.276 * 0.04)
        lo, hi = 0.0, 1.5
        for _ in range(60):
            b = (lo + hi) / 2
            lo, hi = (b, hi) if math.sin(b) - k1 * (7.937 + 0.513 * math.cos(b)) < 0 else (lo, b)
        s = torch.zeros(4, dtype=torch.float64)
        for _ in range(3000):
            s = R.rig_step(s, 1, 0.2, 0.1, m, True)
        self.assertAlmostEqual(s[3].item(), (lo + hi) / 2, delta=1e-4)


class SignedDistance(unittest.TestCase):
    def test_truncated_transform_is_exact_within_its_reach(self):
        """거리 변환의 유효 범위 안에서 전수 계산과 비교"""
        occ = torch.zeros(40, 30, dtype=torch.bool)
        occ[5, 7] = True
        occ[30, 20] = True
        full = edt_sq(occ)
        part = edt_sq(occ, 6)
        near = full <= 36
        self.assertTrue(torch.equal(full[near], part[near]))
        self.assertTrue(bool((part[~near] > 36).all()))
        iy, ix = torch.meshgrid(torch.arange(40.0), torch.arange(30.0), indexing="ij")
        brute = torch.minimum((iy - 5) ** 2 + (ix - 7) ** 2, (iy - 30) ** 2 + (ix - 20) ** 2)
        self.assertTrue(torch.equal(full, brute))

class Geometry(unittest.TestCase):
    def test_polygon_distance(self):
        """직사각형 간 이격 거리와 겹침 구분"""
        a = S.rect(np.array([0.0]), np.array([0.0]), np.array([0.0]), 1, 1, 1)      # square -1..1
        b = S.rect(np.array([4.0]), np.array([0.0]), np.array([0.0]), 1, 1, 1)[0]   # square 3..5
        self.assertAlmostEqual(S.polygon_distance(a, b)[0], 2.0)
        c = S.rect(np.array([4.0]), np.array([4.0]), np.array([math.pi / 4]), 1, 1, 1)[0]
        self.assertAlmostEqual(S.polygon_distance(a, c)[0], math.hypot(4, 4) - math.sqrt(2) - 1, places=9)   # its edge x + y = 8 - sqrt(2) to a's corner (1, 1)
        self.assertEqual(S.polygon_distance(a, S.rect(np.array([1.5]), np.array([0.5]), np.array([0.3]), 1, 1, 1)[0])[0], -1.0)

    def test_toll_booth_seen_in_world_cells(self):
        # Islands at 3.5 and 7.5 m: each 0.25 m world cell a face touches reaches at most
        # 0.25 (|cos h| + |sin h|) across the lane at heading h, so the booth looks 3.32..4.0 m wide.
        """회전된 요금소 격자의 실제 통로 폭과 위치 확인"""
        sc = S.toll_checkpoint()
        lo, hi = S.booth_free_span(sc)
        h = sc.lane.heading
        self.assertGreaterEqual(hi - lo, 4.0 - 2 * 0.25 * (abs(math.cos(h)) + abs(math.sin(h))) - 0.05)
        self.assertLessEqual(hi - lo, 4.0)
        self.assertGreaterEqual(lo, 3.5 - 0.05)
        self.assertLessEqual(hi, 7.5 + 0.05)


if __name__ == "__main__":
    unittest.main()
