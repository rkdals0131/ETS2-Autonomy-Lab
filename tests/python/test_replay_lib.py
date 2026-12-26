"""The planner replay's pure parts (apps/replay) without ROS, the game or a bag: a pose from its CDR bytes,
the provider's snapshot line, times and route schedules from the command line, the switch combinations
(the traffic rules switch is the launcher's), the lane geometry, the decision words, runs of a value,
event matching between two replays, the junction turn signal verdict, and the passage of a stop line.

Run: py -3 -m unittest tests.python.test_replay_lib -v   (or pixi run test-python)

검증 수준: 구성요소 시험  [replay_lib](../../apps/replay/replay_lib.py)
"""
import json
import math
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "replay"))
sys.path.insert(0, str(ROOT / "apps" / "launcher"))
import replay_lib as rl  # noqa: E402

START = 1796059831122024500   # 2026-12-01 02:30:31.1225 KST


def pose_cdr(x, y, z, yaw, frame="world", sec=5, nanosec=7):
    """A geometry_msgs/PoseStamped as the bag holds it (CDR little endian)."""
    body = struct.pack("<iI", sec, nanosec)
    name = frame.encode() + b"\0"
    body += struct.pack("<I", len(name)) + name
    body += b"\0" * ((8 - len(body) % 8) % 8)
    body += struct.pack("<7d", x, y, z, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    return b"\x00\x01\x00\x00" + body


class PoseAndSnapshotTest(unittest.TestCase):
    def test_pose_from_cdr(self):
        """CDR에서 차량 자세와 시각 복원"""
        for frame in ("world", "map", "w"):   # the pose's alignment after frame ids of each length
            x, y, z, yaw = rl.pose_from_cdr(pose_cdr(4684.94, 17573.37, 2.73, math.radians(173.86), frame))
            self.assertAlmostEqual(x, 4684.94)
            self.assertAlmostEqual(y, 17573.37)
            self.assertAlmostEqual(z, 2.73)
            self.assertAlmostEqual(math.degrees(yaw), 173.86, places=6)
        with self.assertRaises(ValueError):
            rl.pose_from_cdr(b"\x00\x00\x00\x00" + b"\0" * 80)   # big endian

    def test_snapshot_line(self):
        """한 줄의 위치 기록을 재생 입력으로 변환"""
        data = json.loads(rl.snapshot_line(10.0, 20.0, 3.0, math.radians(90)))
        placement = data["sdk"]["truck.world.placement"]["value"]
        self.assertEqual(placement["position_m"], [10.0, 3.0, -20.0])   # game x, height, z = -y
        self.assertAlmostEqual(placement["euler_rotations"][0], 0.0)   # facing ROS +y = game -z
        east = json.loads(rl.snapshot_line(0, 0, 0, 0.0))["sdk"]["truck.world.placement"]["value"]
        self.assertAlmostEqual(east["euler_rotations"][0], -0.25)
        self.assertNotIn("\n", rl.snapshot_line(1, 2, 3, 4))


class SpeedOffsetTest(unittest.TestCase):
    def test_offset_from_drive_log(self):
        # drive.log of the 2026-12-10 02:36 drive (bridge/recordings/logs/20261210-023642): armed at +9 %; a later
        # line in km/h and one at the limit itself are made up from the same format (session's offset text).
        """주행 로그에서 지도 좌표 보정량 추출"""
        log = ("02:38:25.513 Driving armed; owner=speed-34488-891551258316000, epoch=5, axes=7, autopilot at the limit +9 %, "
               "at most 90 km/h. The pad's LB+RT or the cruise control button disengages.\n"
               "02:40:00.000 Disengaged.\n"
               "03:03:45.141 Driving armed; owner=speed-1, epoch=7, axes=7, autopilot at the limit +12 km/h, at most 90 km/h.\n"
               "03:20:00.000 Driving armed; owner=speed-1, epoch=8, axes=7, autopilot at the limit, at most 90 km/h.\n")
        self.assertEqual(rl.offset_from_drive_log(log, "03:02:20.0"), ("percent", 9.0))
        self.assertEqual(rl.offset_from_drive_log(log, "03:10:00.0"), ("kmh", 12.0))
        self.assertEqual(rl.offset_from_drive_log(log, "03:30:00.0"), ("percent", 0.0))
        self.assertEqual(rl.offset_from_drive_log(log, "02:30:00.0"), ("percent", 9.0))
        self.assertIsNone(rl.offset_from_drive_log("02:40:00.000 Disengaged.\n"))

    def test_parse_offset(self):
        """수동 보정값 해석과 잘못된 값 거부"""
        self.assertEqual(rl.parse_offset("9%"), ("percent", 9.0))
        self.assertEqual(rl.parse_offset("10 km/h"), ("kmh", 10.0))
        with self.assertRaises(ValueError):
            rl.parse_offset("9")


class TimesAndSwitchesTest(unittest.TestCase):
    def test_parse_time(self):
        """시각 표현을 재생 기준 시간으로 변환"""
        self.assertEqual(rl.parse_time("+12.5", START), START + 12_500_000_000)
        self.assertEqual(rl.parse_time("0", START), START)
        self.assertEqual(rl.clock_text(rl.parse_time("02:30:41.5", START)), "02:30:41.5")
        self.assertEqual(rl.parse_time("02:30:41.5", START) - START, 10_377_975_500)
        late = 1796050800 * 10**9 + 23 * 3600 * 10**9   # a start late in the evening, a time after midnight
        self.assertGreater(rl.parse_time("00:10:00", late), late)
        with self.assertRaises(ValueError):
            rl.parse_time("half past two", START)

    def test_parse_route_at(self):
        """시각별 경로 선택 인자 검증"""
        schedule = rl.parse_route_at(["02:32:07.7=b.json", "+0=none", "02:30:41.5=a.json"], START)
        self.assertEqual([p for _, p in schedule], [None, "a.json", "b.json"])
        self.assertEqual(schedule[0][0], START)
        with self.assertRaises(ValueError):
            rl.parse_route_at(["02:30:41.5"], START)

    def test_unavailable_route(self):
        """경로가 없을 때 이전 경로 좌표를 사용하지 않음"""
        route = rl.unavailable_route(revision=3)
        self.assertEqual(route["unavailable"], "no route")
        self.assertNotIn("polyline", route)   # the planner's route_goal_from_json: no goal

    def test_switch_names(self):
        """재생할 운전 보조 설정 이름 검증"""
        self.assertEqual(rl.switch_names("rules"), list(rl.RULE_SWITCHES))
        self.assertEqual(rl.switch_names("off"), [])
        self.assertEqual(rl.switch_names("destination_stop, signals,barriers"), ["signals", "barriers", "destination_stop"])
        with self.assertRaises(ValueError):
            rl.switch_names("signals,lights")

    def test_rules_are_the_launchers_switch(self):
        """런처와 재생기가 동일한 계획 규칙을 사용"""
        import launcher
        import replay
        self.assertEqual(replay.planner_command("lane.json", "rules", "E", []),
                         launcher.planner_command("lane.json", {"stops": True}, "E"))
        base = launcher.planner_command("lane.json", {"stops": False}, "E")
        self.assertEqual(replay.planner_command("lane.json", "barriers,signals", "E", ["yield_margin_s:=3.0"]),
                         base + ["-p", "signals:=true", "-p", "barriers:=true", "-p", "yield_margin_s:=3.0"])
        self.assertIn("command:=true", base)
        # The rules switch names exactly the bool parameters the launcher passes.
        rules = launcher.planner_command("lane.json", {"stops": True}, "E")[len(base):]
        self.assertEqual([p.split(":=")[0] for p in rules if p != "-p"], list(rl.RULE_SWITCHES))

    def test_switches_from_planner_log(self):
        """계획기 로그에서 실행 당시 설정 복원"""
        drive2 = ("02:30:25.171 Planner (commands the turn signal): C:\\x\\behavior.xml, 48 nodes -> /ets2/planning/behavior; "
                  "stops -> /ets2/planning/stop: traffic lights on, barriers on, destination on")
        self.assertEqual(rl.switches_from_planner_log(drive2), ["signals", "barriers", "destination_stop"])
        drive1 = "01:07:29.322 Planner (commands the turn signal): x, 37 nodes -> /ets2/planning/behavior; traffic lights shown only (signals:=false)"
        self.assertEqual(rl.switches_from_planner_log(drive1), [])
        now = ("Planner (commands the turn signal): x, 50 nodes -> /ets2/planning/behavior; stops -> /ets2/planning/stop: traffic lights on, "
               "barriers on, destination on, junction yields on, stop signs on; junction turn signals on; manual toll booths paid -> /ets2/planning/activate")
        self.assertEqual(rl.switches_from_planner_log(now), [n for n in rl.RULE_SWITCHES if n != "scene_junction_speed_cap"])

    def test_seed_and_logs_folder(self):
        """녹화 폴더에 대응하는 초기 상태와 로그 탐색"""
        log = "02:30:25.414 route: x\n02:30:25.437 map: synchronous open for (4799,-17565) margin 4000, nothing loading\n"
        self.assertEqual(rl.seed_from_follow_log(log), (4799.0, 17565.0))
        self.assertIsNone(rl.seed_from_follow_log("nothing here"))
        self.assertEqual(rl.parse_seed("1.5,-2"), (1.5, -2.0))
        names = ["20261201-005959", "20261201-010720", "20261201-023018", "gt-path", "20261201-023018-x"]
        self.assertEqual(rl.find_logs_folder(names, "20261201-010731-6e11b4e7"), "20261201-010720")
        self.assertEqual(rl.find_logs_folder(names, "20261201-023026-702b3e07"), "20261201-023018")
        self.assertIsNone(rl.find_logs_folder(names, "20261201-120000-aaaa"))


class LaneTest(unittest.TestCase):
    def setUp(self):
        # East 100 m, then north 50 m; arc lengths from 1000.
        self.lane = rl.Lane({"path_id": 7, "start_s": 1000.0, "points": [[0, 0], [50, 0], [100, 0], [100, 50]]})

    def test_project(self):
        """경로 시작 거리와 좌표를 반영해 위치 투영"""
        s, lateral, inside = self.lane.project(30, 2)
        self.assertAlmostEqual(s, 1030)
        self.assertAlmostEqual(lateral, 2)          # left of the lane: positive
        self.assertTrue(inside)
        s, lateral, inside = self.lane.project(103, 20)
        self.assertAlmostEqual(s, 1120)
        self.assertAlmostEqual(lateral, -3)         # right of the northward leg
        self.assertFalse(self.lane.project(-5, 0)[2])
        self.assertFalse(self.lane.project(100, 60)[2])
        self.assertAlmostEqual(self.lane.end_s, 1150)

    def test_at(self):
        """경로 진행거리에 대응하는 좌표 보간"""
        x, y, heading = self.lane.at(1125)
        self.assertAlmostEqual(x, 100)
        self.assertAlmostEqual(y, 25)
        self.assertAlmostEqual(heading, math.pi / 2)
        self.assertEqual(self.lane.at(0)[:2], (0.0, 0.0))     # clamped

    def test_lateral_distances(self):
        """차로 중심과 측면 거리 산출"""
        d = rl.lateral_distances([[10, 0.5], [60, -1], [-10, 0]], self.lane)
        self.assertEqual(len(d), 2)                  # the point before the start is not compared
        self.assertAlmostEqual(d.max(), 1)

    def test_needed_decel(self):
        """저속과 정지 여유 거리 부족 조건에서 감속도 계산"""
        self.assertAlmostEqual(rl.needed_decel(20, 82), 400 / 160)
        self.assertEqual(rl.needed_decel(0.05, 1), 0)
        self.assertEqual(rl.needed_decel(10, 1.5), math.inf)

    def test_flow_vehicles(self):
        """충돌 가능 지점으로 접근하는 차량 선별"""
        approach = [[-80 + 3 * i, 0] for i in range(27)] + [[0, 0]]   # toward the conflict point (0, 0) along +x
        vehicles = [{"id": 1, "x": -40, "y": 1, "yaw": 0.0, "speed": 10},      # on it
                    {"id": 2, "x": -20, "y": 0, "yaw": math.pi, "speed": 10},  # the other way
                    {"id": 3, "x": -30, "y": 4, "yaw": 0.0, "speed": 10},      # too far aside
                    {"id": 4, "x": 10, "y": 0, "yaw": 0.0, "speed": 5},        # past the point, within the extension
                    {"id": 5, "x": 30, "y": 0, "yaw": 0.0, "speed": 5}]        # beyond it
        found = rl.flow_vehicles(approach, vehicles)
        self.assertEqual([f[0] for f in found], [4, 1])
        self.assertAlmostEqual(found[1][1], 40)
        self.assertAlmostEqual(found[0][1], -10)


class DecisionWordsTest(unittest.TestCase):
    def test_parts(self):
        """재생 로그에서 신호와 양보 등 판단 항목 분리"""
        text = ("standby (assistance off); traffic light: stop (state unknown, stopping until green) [shown only]; "
                "stop sign: stopping; junction: yield (a vehicle with priority 12 over our 10); turn signal right for the junction; limit 60 in 380 m")
        p = rl.decision_parts(text)
        self.assertEqual(p["main"], "standby (assistance off)")
        self.assertEqual(p["light"], "stop (state unknown, stopping until green)")
        self.assertEqual(p["shown_only"], ["light"])
        self.assertEqual(p["stop_sign"], "stopping")
        self.assertEqual(rl.state_and_reason(p["junction"]), ("yield", "a vehicle with priority 12 over our 10"))
        self.assertEqual(p["junction_blinker"], "right")
        self.assertEqual(p["limit"], "limit 60 in 380 m")
        b = rl.decision_parts("keep lane; barrier: stop (barrier closed (manual booth)); barrier: paying: press 1")
        self.assertEqual(b["barrier"], "stop (barrier closed (manual booth))")
        self.assertEqual(b["toll"], "paying: press 1")
        self.assertEqual(rl.decision_parts("; traffic light: go (green)")["main"], "")
        self.assertEqual(rl.decision_parts("keep lane; arrived at the destination: take over")["destination"], "arrived at the destination: take over")

    def test_main_kind(self):
        """계획기 판단을 주행 유형별로 분류"""
        self.assertEqual(rl.main_kind("lane change right (route): signalling"), ("lane_change", 1, "route", "signalling"))
        self.assertEqual(rl.main_kind("lane change left: moving over"), ("lane_change", -1, "", "moving over"))
        self.assertEqual(rl.main_kind("overtake possible: signal left to confirm")[:2], ("propose_overtake", -1))
        self.assertEqual(rl.main_kind("keep right possible: signal right to confirm")[:2], ("propose_keep_right", 1))
        self.assertEqual(rl.main_kind("route lane change held: stopping at a traffic light")[0], "held")
        self.assertEqual(rl.main_kind("standby (assistance off)")[0], "standby")
        self.assertEqual(rl.main_kind("")[0], "")

    def test_normalized(self):
        """표현 차이를 제거하고 동등한 주행 판단 비교"""
        text = "keep lane; traffic light: go (green); junction: go (clear); turn signal left for the junction; limit 50 in 100 m"
        self.assertEqual(rl.normalized_decision(text), "keep lane; traffic light: go (green)")
        self.assertEqual(rl.normalized_decision("standby (assistance off); traffic light: stop (red) [shown only]"),
                         "standby (assistance off); traffic light: stop (red) [shown only]")


class RunsAndMatchingTest(unittest.TestCase):
    def test_episodes(self):
        """같은 결정이 이어진 시간 구간과 첫 시점 확인"""
        samples = [(0.0, None), (0.1, "a"), (0.2, "a"), (0.3, "b"), (0.4, None), (0.5, "a"), (2.0, "a")]
        eps = rl.episodes(samples, gap_s=0.5)
        self.assertEqual([(e["value"], e["start"], e["end"]) for e in eps], [("a", 0.1, 0.2), ("b", 0.3, 0.3), ("a", 0.5, 0.5), ("a", 2.0, 2.0)])
        self.assertEqual((eps[0]["first"], eps[0]["last"]), (1, 2))

    def test_flapping(self):
        """짧은 시간 안에 되돌아오는 결정 검출"""
        eps = [{"start": 0, "end": 5, "value": "x"}, {"start": 6, "end": 6.5, "value": "x"}, {"start": 20, "end": 30, "value": "x"}]
        flagged = rl.flapping(eps)
        self.assertEqual(len(flagged), 1)
        self.assertIs(flagged[0][0], eps[1])
        self.assertIn("0.5 s", flagged[0][1])   # how long it lasted
        self.assertIn("1.0 s", flagged[0][1])   # how soon it came back

    def test_change_events_and_matching(self):
        """두 재생 결과에서 같은 상태 변경 사건 연결"""
        self.assertEqual(rl.change_events([(0, 1), (1, 1), (2, 2), (3, 1)]), [(0, 1), (2, 2), (3, 1)])
        a = [(1.0, "stop"), (5.0, "go"), (9.0, "stop")]
        b = [(1.2, "stop"), (5.5, "go"), (8.95, "stop"), (12.0, "go")]
        pairs, only_a, only_b = rl.match_events(a, b, 0.3)
        self.assertEqual([(x, y) for x, y, _ in pairs], [(1.0, 1.2), (9.0, 8.95)])
        self.assertEqual(only_a, [(5.0, "go")])
        self.assertEqual(only_b, [(5.5, "go"), (12.0, "go")])

    def test_binned_differences(self):
        """시간 구간별 재생 결과 차이 집계"""
        recorded = [(0.0, 0), (1.0, 1), (2.0, 0)]
        replay = [(0.0, 0), (1.3, 1), (2.0, 0)]
        fraction, intervals, compared = rl.binned_differences(recorded, replay, 0.05, 2.9, stale_s=5)
        self.assertEqual(compared, 29)
        self.assertEqual(len(intervals), 1)
        start, end, va, vb = intervals[0]
        self.assertEqual((va, vb), (1, 0))
        self.assertAlmostEqual(start, 1.05)
        self.assertAlmostEqual(end, 1.25)
        self.assertAlmostEqual(fraction, 26 / 29)
        # No reference value (before the recording's first message): not compared.
        _, _, compared = rl.binned_differences([(1.0, 0)], [(0.0, 0)], 0.05, 2.0, stale_s=5)
        self.assertEqual(compared, 10)

    def test_blinker_verdict(self):
        """회전 방향과 방향지시등 작동 여부 대조"""
        self.assertTrue(rl.turn_direction_ok(1, -85))
        self.assertFalse(rl.turn_direction_ok(-1, -85))
        self.assertFalse(rl.turn_direction_ok(1, -5))
        self.assertEqual(rl.blinker_verdict(1, -90, -84.8, True)[0], True)
        self.assertEqual(rl.blinker_verdict(1, 90, 84.8, True)[0], False)      # the map turns left
        self.assertEqual(rl.blinker_verdict(-1, 90, -30, True)[0], False)      # the truck turned right
        self.assertEqual(rl.blinker_verdict(1, -7, 9.1, True)[0], True)        # an exit
        self.assertIsNone(rl.blinker_verdict(1, 0, 4, False)[0])               # the truck went another way
        self.assertIsNone(rl.blinker_verdict(1, None, None, None)[0])

    def test_stall_windows(self):
        """정체 시간 구간의 시작과 끝 판별"""
        s = 10**9
        late = [{"t_ns": 10 * s, "late_ms": 30}, {"t_ns": 20 * s, "late_ms": 900}, {"t_ns": int(20.2 * s), "late_ms": 700},
                {"t_ns": int(20.6 * s), "late_ms": 300}, {"t_ns": 40 * s, "late_ms": 150}]
        windows = rl.stall_windows(late)
        self.assertEqual([(w["start_ns"], w["end_ns"], w["max_late_ms"], w["messages"]) for w in windows],
                         [(20 * s, int(20.6 * s), 900, 3), (40 * s, 40 * s, 150, 1)])
        self.assertIs(rl.in_windows(int(21.5 * s), windows), windows[0])    # within 1 s after its end
        self.assertIsNone(rl.in_windows(int(19.9 * s), windows))
        self.assertIsNone(rl.in_windows(30 * s, windows))

class NeuralTimelineTest(unittest.TestCase):
    def test_network_and_legacy_diagnostics(self):
        """[재생 보고서](../../apps/replay/report.py)는 신경망 선택을 기록하고 보류 여부가 있는 판단만 집계한다."""
        import csv
        import gzip
        import tempfile
        import report

        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory)
            run = dict(play_from_ns=START, play_to_ns=START+10**9, rate=1.)
            with (out/"neural.jsonl").open("w", encoding="utf8") as f:
                for t, branch in enumerate(("v3-raw", "keep")):
                    print(json.dumps(dict(kind="answer", t=t, t_ns=START+(t+1)*10**8, branch=branch,
                                          controls={"accel": [-.5]}, latency_ms=10)), file=f)
            with gzip.open(out/"neural-20261226-221450.jsonl.gz", "wt", encoding="utf8") as f:
                print(json.dumps(dict(t=0, architecture="v4", choice=0, lever=-1)), file=f)
                print(json.dumps(dict(t=1, held=True)), file=f)
            result = report.neural_timeline(out, run)
            self.assertEqual((result["diagnostics"], result["held"]), (1, 1))
            with (out/"neural.csv").open(encoding="utf8") as f:
                first = next(csv.DictReader(f))
            self.assertEqual((first["choice"], first["lever"], first["held"]), ("0", "-1", ""))




class PassageTest(unittest.TestCase):
    """report.passage over a straight drive that slows to a stop 3 m before a line and goes on."""

    def test_stop_then_pass(self):
        """먼저 정지한 뒤 정지선을 통과하는 경우 구분"""
        import numpy as np
        import report

        class FakeBag:
            pass
        bag = FakeBag()
        t = np.arange(0, 20, 0.1)
        speed = np.where(t < 8, 10 - 1.25 * t, np.where(t < 10, 0.0, (t - 10) * 1.0))
        x = np.concatenate([[0.0], np.cumsum(speed[:-1] * 0.1)])
        bag.pose_t = (t * 1e9).astype(np.int64)
        bag.x, bag.y, bag.yaw = x, np.zeros_like(x), np.zeros_like(x)
        bag.speed = report.Series()
        for ti, v in zip(bag.pose_t, speed):
            bag.speed.add(int(ti), float(v))
        bag.speed.finish()
        bag.speed_v = speed
        line_x = x[85] + 6 + 3          # 3 m ahead of the front bumper (6 m) where it stood
        crossed, pass_v, min_v, min_along = report.passage(bag, 0, int(20e9), line_x, 0.0, 0.0, 6.0)
        self.assertIsNotNone(crossed)
        self.assertGreater(crossed, int(10e9))
        self.assertEqual(min_v, 0.0)
        self.assertAlmostEqual(min_along, 3.0, places=1)
        crossed, _, _, _ = report.passage(bag, 0, int(5e9), line_x, 0.0, 0.0, 6.0)
        self.assertIsNone(crossed)


class TrafficIntentUpgradeTest(unittest.TestCase):
    """with_empty_intent (P1-17): an ets2_msgs 0.7.0 TrafficState's CDR with the 0.8.0 intent sequences
    appended empty (checked against the fifth drive's messages and the installed 0.8.0 type in the session)."""

    def test_appended_empty_and_aligned(self):
        """빈 교통 자료를 시간축에 맞춰 추가"""
        old = bytes([0, 1, 0, 2]) + b"\x07" * 10   # body of 10 bytes, options saying 2 padding bytes
        new = rl.with_empty_intent(old)
        self.assertEqual(len(new), 4 + 10 + 2 + 4 * rl.TRAFFIC_INTENT_SEQUENCES)
        self.assertEqual(new[:4], bytes([0, 1, 0, 0]))
        self.assertEqual(new[4:14], old[4:])
        self.assertEqual(set(new[14:]), {0})
        aligned = bytes([0, 1, 0, 0]) + b"\x07" * 8
        self.assertEqual(len(rl.with_empty_intent(aligned)), 12 + 4 * rl.TRAFFIC_INTENT_SEQUENCES)

    def test_needs_it_only_when_it_helps(self):
        """재생에 필요한 경우만 교통 자료 요구"""
        old = bytes([0, 1, 0, 0]) + b"\x07" * 8
        new_len = len(rl.with_empty_intent(old))

        def deserialize(data):
            if len(data) != new_len:
                raise RuntimeError("Fast CDR exception")
            return data
        self.assertTrue(rl.traffic_needs_intent(old, deserialize))
        self.assertFalse(rl.traffic_needs_intent(rl.with_empty_intent(old), deserialize))

        def never(data):
            raise RuntimeError("broken")
        with self.assertRaises(RuntimeError):
            rl.traffic_needs_intent(old, never)


if __name__ == "__main__":
    unittest.main()
