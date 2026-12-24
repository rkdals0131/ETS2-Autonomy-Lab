"""녹화 재생의 공간 격리와 비교 단위.

검증 수준: 단위 시험
[구간 재생](bag_parity.py)
"""
import json
from pathlib import Path
import subprocess
import tempfile
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import bag_parity as bp


class BagParityTest(unittest.TestCase):
    def test_receipt_state(self):
        """정책 로그와 bag을 단계 번호로 연결해 중복 수신, 해제 상태와 상태 유실을 구분한다.
        앞 응답을 기다린 시간이 다음 처리 시간에 중복되지 않아야 한다.
        [수신 시점 집계](sil_replay.py)
        """
        import gzip

        def answer(step):
            stamp = (step-1)*100_000_000
            return SimpleNamespace(data=json.dumps(dict(kind="answer", policy_step=step, policy_log="p.gz",
                                                        stamp_ns=stamp, answer_ns=step*160_000_000,
                                                        branch="v3-hybrid", choice=-1)))

        rows = [(0., "drive/state", SimpleNamespace(armed=False, active=False)),
                (.02, "planning/neural", answer(1)), (.03, "planning/neural", answer(1)),
                (.12, "drive/state", SimpleNamespace(armed=True, active=True)),
                (.14, "planning/neural", answer(2)), (.42, "planning/neural", answer(3))]
        with tempfile.TemporaryDirectory() as tmp, patch.object(bp.sil_replay, "messages", return_value=rows):
            path = Path(tmp)/"p.gz"
            with gzip.open(path, "wt", encoding="utf8") as stream:
                for step, mask in [(2, [1, 4]), (1, [6, 2]), (3, [1, 1]), (4, [4, 4])]:
                    print(json.dumps(dict(policy_step=step, branch="v3-hybrid", choice=-1, zero_mask=mask,
                                          corridor_meta=[220., 10000., 10000., 32.])), file=stream)
            audit = bp.sil_replay.policy_audit(Path(tmp), path)
            counted = audit["policy_at_receipt"]
        self.assertAlmostEqual(audit["policy_timing"]["service_p99_ms"], 160.)
        self.assertIsNone(audit["game_fine"])
        self.assertEqual(counted["disarmed"]["drivable_all"], 1)
        self.assertEqual(counted["active"]["drivable_all"], 0)
        self.assertEqual(counted["active"]["all_zero"], 1)
        self.assertEqual(counted["unknown"]["answers"], 1)
        self.assertEqual(counted["not_received"]["answers"], 1)

    def test_screening(self):
        """한 영역이라도 빠지면 보류하고 경계에 닿는 구간도 제외한다."""
        audit = dict(decisions={"a":"allow", "b":"exclude"})
        self.assertEqual(bp.screening(audit, "a"), "eligible")
        self.assertEqual(bp.screening(audit, "b"), "excluded")
        self.assertEqual(bp.screening(audit, "c"), "unknown")
        areas = dict.fromkeys(("s56-lyon", "s57-reims", "s63-stuttgart", "s68-hamburg",
                               "s68-leipzig", "maps-dec13/game-13"), [0, 0, 5, 5])
        index = dict(sealed=areas, extents={"cross": [-1, 5, 9, 10], "clear": [6, 6, 8, 8]})
        self.assertEqual(bp.screening(index, "missing"), "unknown")
        self.assertEqual(bp.screening(index, "cross"), "excluded")
        self.assertEqual(bp.screening(index, "clear"), "eligible")
        areas.pop("maps-dec13/game-13")
        self.assertEqual(bp.screening(index, "clear"), "unknown")

    def test_stop_before_next_message(self):
        """두 지점 사이에 봉인 구역이 걸리면 이후 프레임을 읽지 않는다."""
        def poses():
            for x in (-40, 40):
                pose = SimpleNamespace(position=SimpleNamespace(x=x, y=0))
                yield 0., "", SimpleNamespace(pose=pose)
            self.fail("Continued after crossing")
        with patch.object(bp.sil_replay, "messages", return_value=poses()):
            self.assertEqual(bp.locate(None, {(0,0): [((0,149),(1,149))]}), "exclude")

    def test_line_distance(self):
        """대각선의 외접 사각형 안에 있어도 실제 선에서 멀면 제외하지 않는다."""
        self.assertFalse(bp.close_segments((0,500),(1,500),(0,0),(500,500)))
        self.assertTrue(bp.close_segments((0,150),(1,150),(0,0),(500,0)))
        self.assertTrue(bp.close_segments((0,1),(0,-1),(-1,0),(1,0),0))

    def test_segment(self):
        """같은 양 끝점을 잇는 우회 경로와 지도 버전 변경을 캐시에서 구별한다."""
        path = [(0, 0, 0), (100, 0, 0)]
        key = bp.segment_key("a", path)
        self.assertNotEqual(key, bp.segment_key("b", path))
        self.assertNotEqual(key, bp.segment_key("a", bp.anchors([path[0], (50,60,0), path[1]])))

    def test_coverage(self):
        """경로에 붙어 있어도 벽 뒤의 도로는 연결 거리에 포함하지 않는다."""
        lanes = [dict(id=i+1, points=[[10*i, 0], [10*i+10, 0]], width_m=4, next=[i+2])
                 for i in range(2)]
        trace = [(x, 0, 0) for x in (0,10,20)]
        self.assertEqual(bp.coverage(dict(lanes=lanes), 1, trace)["connected_m"], 20)
        lanes[1]["player_blocked"] = True
        self.assertEqual(bp.coverage(dict(lanes=lanes), 1, trace)["connected_m"], 10)

    def test_command_join(self):
        """수신이 몰린 398초의 두 주기는 SDK 시각이 증명할 때만 서로 구분된다.
        [기록 제어](replay_drive.py)"""
        from replay_drive import command_indices
        seq = [(397.968, dict(seq=8074, epoch=3)), (397.9735, dict(seq=8075, epoch=3)),
               (398.0007474, dict(seq=8076, epoch=3))]
        assists = [(397.9686, 387484500000, None), (397.9961867, 387517832000, None),
                   (398.0008475, 387551164000, None)]
        with self.assertRaises(ValueError):
            command_indices(seq, assists, {})
        debug = {8074: dict(stamp_ns=387484500000), 8076: dict(stamp_ns=387551164000)}
        np.testing.assert_array_equal(command_indices(seq, assists, debug), [0, 1, 2])

    def test_ordering(self):
        """한쪽의 동점이나 조기 종료는 후보 우열이 역전된 쌍의 분모에서 제외한다.
        [후보 비교](bag_branches.py)"""
        from bag_branches import ordering
        a = [1,2,3,4]+[None]*12
        b = [2,1,2,None]+[None]*12
        self.assertEqual(ordering(dict(normal=dict(values=a), assertive=dict(values=b))), (2,1))

    def test_unknown_cargo_at_speed(self):
        """화물 토픽이 없는 트레일러가 한 프레임에 25m/s에서 정지하지 않아야 한다.
        [차량 응답](../src/plant_replay.cpp)"""
        frame = dict(epoch=8, clutch=0, gear=13, v=25.4, rpm=1243, torque=0,
                     x=0, y=0, yaw=0, hitch=0, applied=0, gas=.2, pedal=0, retarder=0,
                     grade=0, trailer=True, lowered=True, job={},
                     u=dict(steer=0, throttle=.2, brake=0, ret=0, motor=False, reverse=0, up=0))
        with tempfile.TemporaryDirectory() as tmp:
            source, output = Path(tmp)/"frames.jsonl", Path(tmp)/"plant.csv"
            source.write_text("".join(json.dumps(dict(frame, stamp=t))+"\n" for t in (0, 16666000)))
            subprocess.run([bp.ROOT/"apps/sim/build/plant_replay.exe", source, output, "8"], check=True)
            prediction = np.genfromtxt(output, names=True, delimiter=",")
            self.assertGreater(prediction["mass"], 0)
            self.assertAlmostEqual(float(prediction["roll_v"]), frame["v"], delta=.2)

    def test_retry_at_next_road(self):
        """끊긴 두 도로는 각각 검사하고 점프 거리를 포함하지 않는다."""
        lanes = [dict(id=str(i), kind="road", item=str(i), length_m=40., width_m=4.,
                      points=[[x,0],[x+40,0]], next=[], prev=[]) for i,x in enumerate([0,200])]
        r = bp.road_segments(dict(lanes=lanes), [
            (0, [1,0,0], "0", 0), (1, [10,0,0], "0", 9),
            (2, [201,0,0], "1", 191), (3, [210,0,0], "1", 9)])
        self.assertEqual(r["connected_m"], 18)
        self.assertEqual(len(r["segments"]), 2)

    def test_reversed_pair(self):
        """양쪽 조건 모두 수익이 있고 순서가 반대인 쌍만 역전으로 분류한다.
        [교통 분기](../../learn/traj/v3_stage5_branches.py)"""
        sys.path.insert(0, str(bp.ROOT/"apps/learn"))
        from traj import v3_stage5_branches as b
        for other,label in (([.8,.1],"reversed"),([.1,.2],"stable"),([.1,.1],"tie")):
            with patch.object(b.data,"pair_values",side_effect=[([.2,.4],[]),(other,[])]):
                self.assertEqual(b.compare_pair("train", {}, None, None), label)

    def test_direction_after_shift(self):
        """후진 누적 횟수가 남아도 현재 전진 2단이면 전진하고, 중립에서는 표시 기어를 쓴다.
        [차량 재생](../src/plant_replay.cpp)"""
        frame = dict(epoch=1, clutch=0, gear=2, display=2, v=1, rpm=800, torque=0,
                     x=0, y=0, yaw=0, hitch=0, applied=0, gas=.1, pedal=0, retarder=0,
                     grade=0, trailer=True, lowered=False, job={},
                     u=dict(steer=0, throttle=.1, brake=0, ret=0, motor=False, reverse=1, up=0))
        with tempfile.TemporaryDirectory() as tmp:
            source, output = Path(tmp)/"frames.jsonl", Path(tmp)/"plant.csv"
            rows = [dict(frame, stamp=t) for t in (0,16666000)]
            rows.extend(dict(frame, epoch=2, gear=0, display=-1, v=0, stamp=33332000+i*16666000)
                        for i in range(100))
            source.write_text("".join(json.dumps(r)+"\n" for r in rows))
            subprocess.run([bp.ROOT/"apps/sim/build/plant_replay.exe", source, output, "8"], check=True)
            v = np.genfromtxt(output, names=True, delimiter=",")["roll_v"]
            self.assertGreater(v[0], 0)
            self.assertLess(v[-1], 0)

    def test_horizon(self):
        """중간에 끊긴 적분은 다음 구간과 합치지 않고 단독 트랙터의 관절각을 제외한다."""
        data = dict(elapsed=np.array([.1,1.,3.,.1,1.,3.,5.,7.999]), trailer=np.zeros(8, bool))
        for k in bp.sil_replay.FIELDS[:5]:
            data[k] = np.zeros(8)
            data["roll_"+k] = data["elapsed"]
        result, marks = bp.endpoints(data)
        self.assertEqual(result["1s/0+ kmh"]["v"]["n"], 2)
        self.assertAlmostEqual(result["8s/0+ kmh"]["v"]["rmse"], 7.999)
        self.assertNotIn("hitch", result["3s/0+ kmh"])
        self.assertIn(7, marks)

    def test_following(self):
        """옆 차로의 느린 차를 제외하고 두 차의 길이를 뺀 간격으로 추종 시간을 계산한다."""
        actors = [(1,0,0,0,10,4,-2), (2,14,0,0,5,4,0), (3,7,4,0,0,4,0)]
        self.assertEqual(list(bp.traffic_samples(actors)), [(10,1,-2,2)])
