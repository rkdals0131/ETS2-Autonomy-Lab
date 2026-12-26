"""실제 개발 지도에서 병렬 환경과 분기의 독립성을 확인한다.

검증 수준: 통합 시험
[래퍼](city_vec.py) [배열 입력](../src/city_vec_capi.cpp) [슬롯](../src/city/vector_pool.hpp)
[병렬 전진](../src/city/vector_pool.cpp) [지도 입력](../src/city/live_map.hpp)
[차로 공급](../src/city/native_lanes.cpp) [정책 시계](../src/city/policy_clock.hpp)
[교차로에서 차로 연장](../../../ros2/src/ets2_autonomy/src/control/junction_turn.cpp)
"""
import json
from pathlib import Path
import struct
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "apps/sim/python"))
sys.path.insert(0, str(ROOT / "apps/learn"))

from city_strips import DEFAULT_GAME  # noqa: E402
from city_vec import CityVec  # noqa: E402


def fixed(count):
    traj = np.zeros((count, 80, 4), np.float32)
    traj[..., 0] = np.arange(1, 81) * .8
    traj[..., 3] = 8
    controls = np.zeros((count, 80, 2), np.float32)
    controls[..., 1] = -.125
    return traj, controls, np.zeros(count, np.int32), np.zeros(count, np.uint8)


def options(case, seed, duration):
    runs = json.loads((ROOT/"apps/sim/scenarios/policy_demo.json").read_text(encoding="utf8"))["runs"]
    args = next(r["args"] for r in runs if r["case"] == case)
    return [*args, "--seed", str(seed), "--seconds", str(duration)]


def signature(vec, i):
    state = vec.state(i)
    return tuple(struct.pack("d", x) if isinstance(x, float) else x for x in state.values())


def rollout(cases):
    traces = [[] for _ in cases]
    with CityVec(len(cases)) as vec:
        for i, args in enumerate(cases):
            vec.configure(i, args)
        while slots := vec.step_until_policy():
            for j, i in enumerate(slots):
                traces[i].append((vec.rows[j].objects, signature(vec, i)))
            vec.submit_actions(*fixed(len(slots)))
        for i in range(len(cases)):
            traces[i].append(signature(vec, i))
    return traces


def maps_available():
    if not (Path(DEFAULT_GAME)/"base.scs").is_file():
        return False
    for case in ("open", "city"):
        args = options(case, 0, 1)
        for key in ("--graph", "--route", "--junctions"):
            if key in args and not (ROOT / args[args.index(key)+1]).is_file():
                return False
    return True


@unittest.skipUnless(maps_available(), "게임 지도 또는 개발용 도로 파일이 없습니다.")
class VectorCity(unittest.TestCase):
    def test_input_masks(self):
        """[관측 감사](observation_stats.py)에서 미사용 슬롯을 실제 정지 차량과 구분하고 마지막 소규모 배치도 합산한다."""
        from observation_stats import ObservationStats, WIDTH, views
        stats = ObservationStats()
        rows = np.zeros((3, WIDTH), np.float32)
        agents = views(rows)["agents"]
        agents[:, 0, -1, 6] = 1
        agents[:, 0, -1, 4] = [0, 7, 12]
        agents[0, 1, -1, 4] = 100
        agents[1, 0, -1, 5] = np.nan
        stats.add(rows[:2])
        stats.add(rows[2:])
        actors = stats.summary()["blocks"]["agents"]
        self.assertEqual(actors["valid"], 3)
        self.assertEqual(actors["high"][4], 12)
        self.assertEqual(actors["zero"][4], 1)
        self.assertEqual(actors["nonfinite"][5], 1)

    def test_independent(self):
        """지도 두 곳과 서로 다른 시드에서 동시에 전진한 8개 슬롯의 시계열이 단독 실행과 비트 단위로 같다."""
        cases = [options("open" if i % 2 else "city", 760010+i, 5) for i in range(8)]
        # 단독 실행으로 처음 읽는 지도 형식을 먼저 등록하면 병렬 시작 결함이 보이지 않는다.
        concurrent = rollout(cases)
        solo = [rollout([case])[0] for case in cases]
        for a, b in zip(solo, concurrent, strict=True):
            self.assertGreater(len(b), 1, "정책 호출 없이 종료했습니다.")
            self.assertEqual(len(a), len(b))
            for x, y in zip(a, b, strict=True):
                self.assertEqual(x, y)
        print("독립 실행과 교차 대조", sum(map(len, solo)), "표본")

    def test_service_branch(self):
        """[가상 시계](../src/city/policy_clock.hpp)의 분기는 같은 지연부터 재개하고 원본의 대기열을 바꾸지 않는다."""
        with CityVec(2) as vec:
            vec.configure(0, [*options("open", 850001, 1), "--policy-service-us", "[160000,180000,40000]"])
            self.assertEqual(vec.step_until_policy(), [0])
            vec.submit_actions(*fixed(1))
            self.assertEqual(vec.step_until_policy(), [0])
            self.assertAlmostEqual(vec.rows[0].t, .1)
            vec.snapshot_copy(0, 1)
            # 두 번째 작업 중 0.2초 장면이 0.3초 장면으로 교체된다.
            for slot in (1, 0):
                self.assertEqual(vec.step_until_policy(slots=[slot]), [slot])
                vec.submit_actions(*fixed(1))
                self.assertEqual(vec.step_until_policy(slots=[slot]), [slot])
                self.assertAlmostEqual(vec.rows[0].t, .3)
                self.assertAlmostEqual(vec.state(slot)["t"], .34)
            # 입력이 끝난 뒤 고정 지연으로 돌아가면 서로 다른 조건이 섞인다.
            vec.submit_actions(*fixed(1))
            self.assertEqual(vec.step_until_policy(slots=[0]), [0])
            with self.assertRaises(RuntimeError):
                vec.submit_actions(*fixed(1))

    def test_branch_speed_budget(self):
        """시속 36 km 도로에서 운전자 가산 20%를 적용해 0.3초간 3.6 m만 인정한다.
        재분기한 자식은 부모의 누적 거리를 물려받지 않는다.
        [주행 점수](../../../docs/learning/60_rules_to_network.md#주행-점수)
        [차량 측정](../src/city/city_sim.cpp) [분기 결과](../src/city_vec_capi.cpp)"""
        with CityVec(3) as pool:
            pool.configure(0, [*options("open", 760000, 6.), "--start-limit-kmh", "36",
                               "--speed-offset-percent", "20"])
            pool.step_until_policy(slots=[0])
            for _ in range(3):
                pool.submit_actions(*fixed(1))
                pool.step_until_policy(slots=[0])
            pool.snapshot_copy(0, 1)
            for _ in range(3):
                pool.step_until_policy(slots=[1])
                pool.submit_actions(*fixed(1))
            pool.step_until_policy(slots=[1])
            self.assertAlmostEqual(pool.measures(1)["allowed_m"], 3.6)
            pool.snapshot_copy(1, 2)
            pool.step_until_policy(slots=[2])
            pool.submit_actions(*fixed(1))
            pool.step_until_policy(slots=[2])
            self.assertAlmostEqual(pool.measures(2)["allowed_m"], 1.2)
            self.assertAlmostEqual(pool.measures(1)["allowed_m"], 3.6)

    def test_snapshot_branch(self):
        """분기에서 지연과 레버 이력을 보존하고 전 후보가 탈락한 슬롯만 방향 지시를 취소하고 제동한다."""
        with CityVec(2) as vec:
            vec.configure(0, options("city", 850001, 8))
            for step in range(15):
                self.assertEqual(vec.step_until_policy(), [0])
                vec.submit_actions(*fixed(1), intent=np.array([-1 if step == 14 else 0], np.int32))
            vec.step_until_policy()
            vec.snapshot_copy(0, 1)
            for step in range(15):
                self.assertEqual(vec.step_until_policy(), [0, 1])
                if step == 0:
                    self.assertEqual([r.intent for r in vec.rows], [-1, -1])
                self.assertEqual(signature(vec, 0), signature(vec, 1))
                vec.submit_actions(*fixed(2))
            actions = fixed(2)
            actions[1][1, :, 1] = -4.
            actions[2][:] = 1
            actions[3][1] = 1
            for step in range(10):
                self.assertEqual(vec.step_until_policy(), [0, 1])
                if step:
                    self.assertEqual([(r.lever, r.intent) for r in vec.rows], [(1, 1), (0, 0)])
                vec.submit_actions(*actions)
            self.assertLess(vec.state(1)["v"], vec.state(0)["v"])
            # 이번에는 제출 직후에 이미 다른 명령을 받은 슬롯을 덮어쓴다.
            vec.snapshot_copy(0, 1)
            for _ in range(10):
                self.assertEqual(vec.step_until_policy(), [0, 1])
                self.assertEqual(signature(vec, 0), signature(vec, 1))
                self.assertEqual(vec.scene(0), vec.scene(1))
                vec.submit_actions(*fixed(2))

            # 분기 수집 중 마지막 0.1초 요청이 원본의 시계나 미제출 장면을 바꾸지 않아야 한다.
            vec.step_until_policy()
            saved = signature(vec, 0), vec.scene(0)
            self.assertEqual(vec.step_until_policy(slots=[1]), [1])
            traj, controls, lever, zero = fixed(1)
            vec.submit_actions(traj[:, :1], controls[:, :1], lever, zero)
            self.assertEqual(vec.step_until_policy(slots=[1]), [1])
            self.assertGreater(vec.state(1)["t"], vec.state(0)["t"])
            self.assertEqual((signature(vec, 0), vec.scene(0)), saved)


if __name__ == "__main__":
    if not maps_available():
        print("게임 지도 또는 개발용 도로 파일이 없습니다.")
        raise SystemExit(77)
    else:
        unittest.main()
