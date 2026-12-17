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
            for x in (-500, 500):
                pose = SimpleNamespace(position=SimpleNamespace(x=x, y=0))
                yield 0., "", SimpleNamespace(pose=pose)
            self.fail("Continued after crossing")
        with patch.object(bp.sil_replay, "messages", return_value=poses()):
            self.assertEqual(bp.locate(None, {"zone": [-1,-1,1,1]}), "exclude")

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
