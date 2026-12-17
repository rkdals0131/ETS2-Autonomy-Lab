"""실제 개발 지도의 정책 경계에서 실행 파일과 DLL을 비교한다.

검증 수준: 통합 시험
[래퍼](city_vec.py) [배열 입력](../src/city_vec_capi.cpp) [슬롯](../src/city/vector_pool.hpp)
[병렬 전진](../src/city/vector_pool.cpp) [지도 입력](../src/city/live_map.hpp)
[차로 공급](../src/city/native_lanes.cpp) [정책 시계](../src/city/policy_clock.hpp)
[교차로에서 차로 연장](../../../ros2/src/ets2_autonomy/src/control/junction_turn.cpp)
"""
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "apps/sim/python"))

from city_strips import DEFAULT_GAME  # noqa: E402
from city_vec import CityVec  # noqa: E402


def fixed(count):
    traj = np.zeros((count, 80, 4), np.float32)
    traj[..., 0] = np.arange(1, 81) * .8
    traj[..., 3] = 8
    controls = np.zeros((count, 80, 2), np.float32)
    controls[..., 1] = -.125
    return traj, controls, np.zeros(count, np.int32), np.zeros(count, np.uint8)


def serve():
    points, commands, *_ = fixed(1)
    for line in sys.stdin:
        v = json.loads(line)["ego"]["v"]
        path = [[-.2, -max(.5, .2*v), 0, 0, v], [0, 0, 0, 0, v]]
        path.extend([[(j+1)*.1, *points[0, j].tolist()] for j in range(1, 80, 2)])
        print(json.dumps(dict(branch="v3-hybrid", lever=0, traj=path, controls=dict(
            dt=.1, steer=[0.]*81, accel=commands[0, :, 1].tolist()))), flush=True)


def options(case, seed, duration):
    runs = json.loads((ROOT/"apps/sim/scenarios/stage5_demo.json").read_text(encoding="utf8"))["runs"]
    args = next(r["args"] for r in runs if r["case"] == case)
    return [*args, "--seed", str(seed), "--seconds", str(duration), "--ets2-parity"]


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

    def test_single_executable(self):
        """고정 정책이 동일한 50 Hz 제어 경로로 전달되고 실제 지도에서도 단건 결과를 유지한다."""
        args = options("city", 850001, 12)
        with tempfile.TemporaryDirectory() as folder:
            exe = ROOT/"apps/sim/build/sim_city.exe"
            provider = exe.parent/"city_provider/map_lane_provider.dll"
            subprocess.run([exe, *args, "--game", DEFAULT_GAME, "--provider", provider,
                            "--out", folder, "--no-samples", "--traj-policy", f'"{sys.executable}" "{__file__}" --fixed'],
                           check=True, cwd=ROOT, stdout=subprocess.DEVNULL)
            expected = json.loads((Path(folder)/"metrics.json").read_text(encoding="utf8"))
        with CityVec(1) as vec:
            vec.configure(0, args)
            while vec.step_until_policy():
                vec.submit_actions(*fixed(1))
            state = vec.state(0)
        self.assertEqual((state["end"], state["collisions"], state["red"], state["emergencies"]),
                         (expected["end_reason"], expected["collisions"], expected["red_violations"], expected["acc_emergencies"]))
        self.assertEqual((state["refinds"], expected["lateral"]["policy_refinds"]), (0, 0))
        self.assertAlmostEqual(state["distance"], expected["distance_m"], delta=.05)
        print("단건 대조", state["end"], state["distance"], expected["distance_m"])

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


if __name__ == "__main__":
    if "--fixed" in sys.argv:
        serve()
    elif not maps_available():
        print("게임 지도 또는 개발용 도로 파일이 없습니다.")
        raise SystemExit(77)
    else:
        unittest.main()
