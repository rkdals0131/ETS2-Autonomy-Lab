"""The drive audit's pure parts (apps/audit) without a bag, mcap, matplotlib, ROS or the game: log
parsers, the provider walk attribution, geometry, signal runs, detectors on synthetic signals, the
disengagement reason rules, the ranking and the CSV. The report's Korean sentences are not compared:
only the kinds, severities, confidence values and the numbers and names the evidence carries (docs/35).

Run: py -3 -m unittest tests.python.test_audit_lib -v   (or pixi run test-python)

검증 수준: 구성요소 시험  [audit_lib](../../apps/audit/audit_lib.py) [audit_detect](../../apps/audit/audit_detect.py) [audit_disengage](../../apps/audit/audit_disengage.py) [audit_report](../../apps/audit/audit_report.py)
"""
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "apps" / "audit"))
import audit_lib as al  # noqa: E402
import audit_detect as dt  # noqa: E402
import audit_disengage as dg  # noqa: E402
import audit_report as rp  # noqa: E402

T0 = 1796090899.0   # 2026-12-01 11:08:19 KST


def lines(text):
    return al.parse_log(text, T0)


class TimeAndLogs(unittest.TestCase):
    def test_clock_and_log_time(self):
        """주행 시계와 로그 시각 변환"""
        self.assertEqual(al.clock_text(T0), "11:08:19.0")
        self.assertAlmostEqual(al.log_time(("11", "10", "30.758"), T0), T0 + 131.758, places=3)
        # A log line just after midnight belongs to the next day.
        late = 1796137140.0  # 23:59:00 KST
        self.assertAlmostEqual(al.log_time(("00", "00", "30"), late) - late, 90.0, places=3)

    def test_parse_log_joins_continuation_lines(self):
        """여러 줄로 나뉜 로그를 한 사건으로 복원"""
        entries = lines("11:08:04.925 Waiting\n  more of it\n11:08:05.633 Next\n")
        self.assertEqual(len(entries), 2)
        self.assertEqual(entries[0][1], "Waiting more of it")

    def test_parse_drive_log(self):
        """주행 제어 시작과 해제 시각 추출"""
        d = al.parse_drive_log(lines(
            "11:09:35.748 Driving armed; owner=speed-1, epoch=5, axes=7, set 30.0649 km/h. The cruise control button disengages.\n"
            "11:09:35.787 speed=8.30319 target=4.40632 lcc=steering mass_t=20.3(learning) lead=none\n"
            "11:10:30.758 Disengaged: driver_steering after 54.9 s at 58.1 km/h; last 2 s: driver throttle 1.00 brake 0.00 steering 0.75, "
            "LCC yields, lead 54.2 m, state age max 0 ms; 89 samples in C:\\x\\disengage.jsonl\n"
            "11:23:53.804 Disengaged: lane_end (stopped at the lane end) after 63.8 s at 0.4 km/h; last 2 s: x; 90 samples in y\n"))
        self.assertEqual(d["armed"][0][1], 30.0649)
        self.assertEqual(d["status"][0][1]["speed"], 8.30319)
        self.assertEqual(d["status"][0][1]["mass_t"], 20.3)
        self.assertEqual([x["reason"] for x in d["disengaged"]], ["driver_steering", "lane_end"])
        self.assertEqual(d["disengaged"][1]["detail"], "stopped at the lane end")
        self.assertEqual(d["disengaged"][0]["kmh"], 58.1)

    def test_parse_follow_log(self):
        """경로 추종 기록에서 도로 선택과 예외 분리"""
        f = al.parse_follow_log(lines(
            "11:08:58.527 route: C:\\x\\follow-lane.route.json game revision 2, 39 prefabs\n"
            "11:07:29.568 route: C:\\x\\follow-lane.route.json game revision 5, 0 prefabs, unavailable: no route\n"
            "11:08:58.799 prefab 408 4ba140c5a670001 at (-30252.9, -35581.5): exits [3:2:template28:90.0 2:1:template22:0.0] "
            "through 2, lane rank 0->0, curves [16,33], join 0.000 m 0.00 deg\n"
            "11:10:27.062 end road_end at node 572d9b5fdcb0000 after 572d9b546db0001, SCS (-29901.7, 33.0, 34968.2)\n"
            "11:20:44.286 prefab dlc_balt_225 40d2a82cda4f0001: crossed without curves, 18.5 m at lateral 2.25 m, turn 0.0 deg\n"
            '11:08:58.864 {"revision":1,"path_id":1,"updated":true,"reset":true,"end_reason":"distance_limit"}\n'
            "11:08:09.387 game route: base_ctrl pointer rva 3714fb0\n"))
        self.assertEqual(f["routes"][0]["revision"], 2)
        self.assertEqual(f["routes"][1]["unavailable"], "no route")
        p = f["prefabs"][0]
        self.assertEqual((p["uid"], p["rule"], p["exit"], p["rank_in"]), ("4ba140c5a670001", "through", 2, 0))
        self.assertEqual(p["exits"], [(3, 2, "template28", 90.0), (2, 1, "template22", 0.0)])
        self.assertEqual(f["ends"][0]["y"], -34968.2)  # SCS z is ROS -y
        self.assertEqual(f["no_curves"][0]["length_m"], 18.5)
        self.assertTrue(f["status"][0][1]["reset"])
        self.assertEqual(len(f["other"]), 1)

    def test_parse_follow_log_sites_and_route_ends(self):
        # P1-14's site line before its end line, P1-7's route end line in both formats.
        """사업장 진입과 경로 종료 사유 추출"""
        f = al.parse_follow_log(lines(
            "21:24:07.390 prefab dlc_no_39 2f99e8189c075e90 is a ferry entrance: ferry porto_vec prefab 30626420c1830001 "
            "at node 2f99e8186307ef87; the lane ends at its entry\n"
            "21:24:07.391 end ferry at node 2f99e8186307ef87 after 30e6b74c28430001, SCS (-7362.6, 1.7, 51072.0)\n"
            "21:27:01.790 prefab dlc_no_35 2fee5d0c44c30001 (no curves, the route ends there): company eolo_lines marseille "
            "prefab 2fee5d0c44c30001 at node 2f9ae59453430000; the lane ends at its entry\n"
            "23:46:43.855 prefab 399 4bdf5dad1c80001: the route ends; the lane ends 2.3 m from the route's end (-23196.6, -38990.9), "
            "2.3 m from its goal (-23196.7, -38990.9)\n"
            "21:28:45.167 road 2f9ae5707a430000 template22: the route ends; the lane ends 2.2 m from its goal (-22427.6, -40369.5)\n"))
        self.assertEqual([(s["kind"], s["name"], s["prefab"], s["node"]) for s in f["sites"]],
                         [("ferry", "porto_vec", "30626420c1830001", "2f99e8186307ef87"),
                          ("company", "eolo_lines marseille", "2fee5d0c44c30001", "2f9ae59453430000")])
        self.assertIn("eolo_lines marseille", al.site_text(f["sites"][1]))
        self.assertIs(al.site_at(f["sites"], f["ends"][0]["t"]), f["sites"][0])
        self.assertIsNone(al.site_at(f["sites"], f["ends"][0]["t"] + 1))
        self.assertEqual([r["goal_m"] for r in f["route_ends"]], [2.3, 2.2])
        self.assertEqual(f["other"], [])

    def test_find_logs_folder(self):
        """녹화 자료에 대응하는 로그 위치 선택"""
        names = ["20261201-110751", "20261201-023018", "bash.exe.stackdump", "20261201-110900"]
        self.assertEqual(al.find_logs_folder(names, "20261201-110804-0631f3b5"), "20261201-110751")
        self.assertIsNone(al.find_logs_folder(["20261201-100000"], "20261201-110804-0631f3b5"))


class ProviderWalks(unittest.TestCase):
    def prefab(self, t, x, rank=0):
        return {"t": t, "x": x, "y": 0.0, "rank_in": rank, "rank_out": rank}

    def test_main_walk_is_the_first_of_a_cycle_that_wrote(self):
        """한 갱신 주기에 실제로 기록된 첫 경로 선택"""
        truck = lambda t: (0.0, 0.0)  # noqa: E731
        ps = [self.prefab(10.00, 100), self.prefab(10.01, 400), self.prefab(10.02, 30, 1), self.prefab(10.03, 250, 1),
              self.prefab(20.00, 60)]
        statuses = [(10.1, {"updated": True}), (25.0, {"updated": True})]
        al.assign_walks(ps, statuses, truck)
        self.assertEqual([p["main"] for p in ps], [True, True, False, False, False])
        self.assertEqual(ps[2]["walk"], ps[3]["walk"])
        self.assertNotEqual(ps[1]["walk"], ps[2]["walk"])

    def test_named_paths_pick_the_followed_walk(self):
        # 2026-12-11 01:15:55: the followed lane (path 16, rank 1) and the lane beside it (path 18, rank 0) walked
        # prefab 52969e550e0d0000 4.5 m apart in one cycle; untagged, both counted as the followed walk and the
        # second line read as the lane leaving the route there. The path numbers are the ones the status names.
        """경로 이름으로 추종한 탐색 결과 식별"""
        f = al.parse_follow_log(lines(
            "01:15:55.143 prefab un_14045 52969e550e0d0000 at (10510.7, 26622.0): exits [1:2:un02:0.0 2:1:un01:15.0] "
            "route 2, lane rank 1->0, curves [6,7,1,2], join 0.000 m 0.00 deg, path 16\n"
            "01:15:55.147 prefab un_14045 52969e550e0d0000 at (10509.1, 26626.2): exits [1:2:un02:0.0 2:1:un01:15.0] "
            "through 1, lane rank 0->0, curves [3,4,5], join 0.000 m 0.00 deg, path 18\n"
            '01:15:55.159 {"revision":47,"path_id":16,"updated":true,"reset":false,"left_path_id":18}\n'))
        ps = al.assign_walks(f["prefabs"], f["status"])
        self.assertEqual([(p["path"], p["main"]) for p in ps], [(16, True), (18, False)])

    def test_end_path_needs_the_same_end_reason(self):
        """같은 종료 사유를 가진 경로만 연결"""
        statuses = [(5.01, {"updated": True, "end_reason": "distance_limit", "path_id": 30}),
                    (9.01, {"updated": True, "end_reason": "loop", "path_id": 32})]
        self.assertIsNone(al.end_path(5.0, "loop", statuses))
        self.assertEqual(al.end_path(9.0, "loop", statuses), 32)


class Decisions(unittest.TestCase):
    def test_decision_parts(self):
        """주행 결정과 부가 사유 분리"""
        p = al.decision_parts("keep lane; traffic light: stop (state unknown, can stop) [shown only]; junction: go (clear); "
                              "turn signal right for the junction; limit 70 in 180 m; policy shadow: keep")
        self.assertEqual(p["main"], "keep lane")
        self.assertEqual(p["light"], "stop (state unknown, can stop)")
        self.assertEqual(p["shown_only"], ["light"])
        self.assertEqual(p["junction_blinker"], "right")
        self.assertEqual(p["limit"], "limit 70 in 180 m")
        self.assertEqual(p["policy"], "policy shadow: keep")
        self.assertEqual(al.state_word(p["light"]), "stop")
        self.assertEqual(al.main_kind("lane change left (overtake): signalling"), "lane_change")
        self.assertEqual(al.main_kind("standby (assistance off)"), "standby")


class Runs(unittest.TestCase):
    def test_runs_min_and_join(self):
        """최소 지속 시간과 구간 병합 간격 적용"""
        t = np.arange(10) * 0.1
        mask = np.array([0, 1, 1, 0, 1, 1, 1, 0, 0, 1], dtype=bool)
        self.assertEqual(al.runs(mask, t), [(1, 2), (4, 6), (9, 9)])
        self.assertEqual(al.runs(mask, t, min_s=0.15), [(4, 6)])
        self.assertEqual(al.runs(mask, t, join_s=0.2), [(1, 6), (9, 9)])

    def test_value_runs_and_flapping(self):
        """상태가 빠르게 번갈아 바뀌는 구간 검출"""
        t = [0, 0.1, 0.2, 0.3, 1.0, 1.1, 5.0]
        v = ["stop", "stop", "", "", "stop", "", "stop"]
        eps = al.value_runs(v, t)
        self.assertEqual([(e["start"], e["end"]) for e in eps], [(0, 0.1), (1.0, 1.0), (5.0, 5.0)])
        flagged = al.flapping(eps, short_s=2.0, again_s=3.0)
        self.assertEqual(len(flagged), 2)  # the first comes back within 3 s; the second came back within 3 s

    def test_last_at(self):
        """관측 시각 직전의 마지막 값 선택"""
        times = np.array([0.0, 1.0, 2.0])
        vals = np.array([10.0, 11.0, 12.0])
        self.assertEqual(al.last_at(times, vals, 1.5), 11.0)
        self.assertTrue(math.isnan(al.last_at(times, vals, 5.0, stale_s=1.0)))
        out = al.last_at_many(times, vals, [-1.0, 0.5, 2.2], stale_s=0.5)
        self.assertTrue(math.isnan(out[0]))
        self.assertEqual(out[2], 12.0)

    def test_motion_accel_uses_speed_magnitude(self):
        """후진 시에도 속력 변화로 가감속 산출"""
        sim = np.arange(0, 2, 1 / 60)
        v = 5.0 - 2.0 * sim
        a = al.motion_accel(sim, v)
        self.assertAlmostEqual(float(np.nanmedian(a)), -2.0, places=3)
        # Speeding up backwards is speeding up.
        a = al.motion_accel(sim, -1.0 - 1.5 * sim)
        self.assertAlmostEqual(float(np.nanmedian(a)), 1.5, places=3)

    def test_path_length_skips_jumps(self):
        """위치가 순간적으로 바뀐 구간을 주행거리에서 제외"""
        d = al.path_length([0, 3, 6, 1006], [0, 4, 8, 8])
        self.assertEqual(list(d), [0.0, 5.0, 10.0, 10.0])


class Geometry(unittest.TestCase):
    def test_box_gap(self):
        """차량 경계 상자의 분리와 접촉 거리 계산"""
        one = al.box_corners(0, 0, 0, 4, 2)[0]
        others = al.box_corners([5, 0, 1, 0], [0, 3, 0.5, 0], [0, 0, 0.3, math.pi / 4], [4, 4, 4, 1], [2, 2, 2, 1])
        g = al.box_gap(one, others)
        self.assertAlmostEqual(g[0], 1.0, places=6)    # 1 m apart along x
        self.assertAlmostEqual(g[1], 1.0, places=6)    # 1 m apart along y
        self.assertEqual(g[2], 0.0)                    # overlapping
        self.assertEqual(g[3], 0.0)                    # inside

    def test_truck_boxes(self):
        # Straight rig at the origin against the box trailer's game geometry: the kingpin 0.50 m behind
        # base_link (GT trailer pose + configuration hook in the 2026-12-07 recordings), the body's collision
        # box front 6.654 m and the parking check point 7.045 m from the trailer origin, which is 5.066 m
        # behind the kingpin (scs_box dry_van_136.pmc, ch_3.pmd "hook", research/job_target).
        """굴절각에 따른 트랙터와 트레일러 위치 복원"""
        boxes = dict(al.truck_boxes(0, 0, 0, 5.3, trailer_yaw=0.0))
        self.assertAlmostEqual(boxes["tractor"][:, 0].max(), 5.3)
        kingpin = -0.50
        self.assertAlmostEqual(boxes["trailer"][:, 0].max(), kingpin - 5.066 + 6.654, delta=0.03)
        self.assertAlmostEqual(boxes["trailer"][:, 0].min(), kingpin - 5.066 - 7.045, delta=0.03)
        self.assertAlmostEqual(boxes["trailer"][:, 1].max(), 1.275)   # half the EU 2.55 m width
        # Bent 90 deg left: the front edge is 1.59 m ahead of the kingpin along +y.
        bent = dict(al.truck_boxes(0, 0, 0, 5.3, trailer_yaw=math.pi / 2))
        self.assertAlmostEqual(bent["trailer"][:, 1].max(), 6.654 - 5.066, delta=0.03)

    def test_polyline(self):
        """경로 위 진행거리와 측면 거리 산출"""
        line = al.Polyline([[0, 0], [10, 0], [10, 10]])
        s, lat, inside = line.project(5, 1)
        self.assertEqual((s, lat, inside), (5.0, 1.0, True))
        s, lat, inside = line.project(-3, 0)
        self.assertFalse(inside)
        self.assertAlmostEqual(line.heading_at(15), math.pi / 2)
        self.assertEqual(line.length, 20.0)

    def test_heading_change_and_turn_side(self):
        """방향각의 경계에서도 좌회전과 우회전 구분"""
        a = np.linspace(0, math.pi / 2, 50)
        x, y = 20 * np.sin(a), 20 * (1 - np.cos(a))
        dist = al.path_length(x, y)
        dh = al.heading_change(x, y, a, dist, 0.0, dist[-1])
        self.assertAlmostEqual(dh, 90.0, delta=1.0)
        self.assertTrue(al.turn_side_ok(-1, dh))
        self.assertFalse(al.turn_side_ok(1, dh))
        self.assertIsNone(al.turn_side_ok(1, 5.0))

    def test_revisits_find_a_second_lap(self):
        """같은 장소를 두 번째로 통과한 구간 탐색"""
        a = np.linspace(0, 4 * math.pi, 400)
        t = np.arange(400) * 0.5
        x, y = 30 * np.cos(a), 30 * np.sin(a)
        hits = al.revisits(t, x, y, a + math.pi / 2)
        self.assertTrue(hits)
        self.assertGreater(t[hits[0][0]] - t[hits[0][1]], 30)
        line = np.linspace(0, 1000, 200)
        self.assertEqual(al.revisits(np.arange(200.0), line, line * 0, np.zeros(200)), [])

    def test_needed_decel(self):
        """남은 정지 거리로 필요한 감속도 산출"""
        self.assertAlmostEqual(al.needed_decel(10, 27), 2.0)
        self.assertEqual(al.needed_decel(10, 1.5), math.inf)
        self.assertEqual(al.needed_decel(0, 10), 0.0)


class Replay(unittest.TestCase):
    def test_replay_arrays(self):
        """재생 신호를 시간순 배열로 변환"""
        rows = [{"topic": "/ets2/planning/behavior", "t_ns": 1_000_000_000, "decision": "keep lane", "fsm_active": 3, "fsm_note": "x", "shadow": False},
                {"topic": "/ets2/planning/stop", "t_ns": 1_100_000_000, "path_id": 4, "s": None, "reason": 0, "prefab_uid": 2**60, "number": 0},
                {"topic": "/ets2/planning/turn_signal", "t_ns": 1_200_000_000, "data": 2}]
        out = al.replay_arrays(rows, ("Idle", "Signal", "WaitGap", "Execute", "Done", "Abort"))
        self.assertEqual(out["behavior/fsm_state"][0], "Execute")
        self.assertTrue(math.isnan(out["stop/s"][0]))
        self.assertEqual(int(out["stop/prefab_uid"][0]), 2**60)
        self.assertEqual(out["turn_signal/data"][0], 2.0)


def signals(**groups):
    """audit_detect.Signals from {group: {field: values}} (t included)."""
    data = {}
    for g, cols in groups.items():
        for k, v in cols.items():
            data[f"{g}/{k}"] = np.asarray(v)
    data["meta"] = np.asarray(json.dumps({"start_ns": int(T0 * 1e9), "end_ns": int((T0 + 100) * 1e9), "topics": []}))
    return dt.Signals(data)


class Detectors(unittest.TestCase):
    def vehicle(self, speed, dt_s=1 / 60, t0=T0):
        n = len(speed)
        t = t0 + np.arange(n) * dt_s
        return {"t": t, "speed": np.asarray(speed, float), "sim_us": np.arange(n) * dt_s * 1e6, "paused": np.zeros(n, bool),
                "brake": np.zeros(n), "wz": np.zeros(n)}

    def test_collision_without_brake_and_not_with_it(self):
        """충돌 직전 제동 유무에 따라 이상 상황 구분"""
        v = np.concatenate([np.full(120, 3.3), np.linspace(3.3, 0, 20), np.zeros(120)])
        veh = self.vehicle(v)
        n = len(v)
        found = dt.collisions(signals(vehicle=veh, actuation={"t": veh["t"], "brake_applied": np.zeros(n), "throttle_applied": np.zeros(n)}))
        self.assertEqual(len(found), 1)
        self.assertEqual((found[0]["kind"], found[0]["severity"]), ("collision", 1))
        braking = np.zeros(n)
        braking[100:150] = 1.0  # the pedal a little before the drop: the applied brake lags
        found = dt.collisions(signals(vehicle=veh, actuation={"t": veh["t"], "brake_applied": braking, "throttle_applied": np.zeros(n)}))
        self.assertEqual(found, [])

    def test_reversing(self):
        """후진 구간과 후진 속도 확인"""
        v = np.concatenate([np.zeros(60), np.full(120, -2.0), np.zeros(60)])
        veh = self.vehicle(v)
        pose = {"t": veh["t"], "x": np.cumsum(v) / 60, "y": np.zeros(len(v)), "yaw": np.zeros(len(v))}
        found = dt.reversing(signals(vehicle=veh, pose=pose))
        self.assertEqual(len(found), 1)
        self.assertIn("7.2 km/h", found[0]["evidence"])

    def test_lcc_error_and_merge_reference(self):
        """합류 중 기준 차로를 반영해 차로 유지 오차 평가"""
        n = 200
        t = T0 + np.arange(n) * 0.02
        off = np.zeros(n)
        off[50:120] = 0.8
        merge = np.zeros(n)
        merge[50:80] = 0.8  # the first part is the soft engagement's own reference
        a = {"t": t, "lcc_state": np.ones(n), "lane_change_active": np.zeros(n), "lateral_offset_m": off,
             "merge_offset_m": merge, "heading_error_rad": np.zeros(n), "merge_heading_rad": np.zeros(n),
             "lane_path_id": np.ones(n), "lane_source": np.zeros(n), "lcc_status": np.ones(n),
             "steering_target": np.zeros(n), "steering_applied": np.zeros(n)}
        found = [x for x in dt.lateral(signals(assist=a)) if x["kind"] == "lcc_error"]
        self.assertEqual(len(found), 1)
        self.assertAlmostEqual(found[0]["t0"], t[80], places=6)

    def test_late_stop(self):
        """정지 목표까지 남은 거리가 부족한 제동 검출"""
        n = 50
        t = T0 + np.arange(n) * 0.1
        stop = {"t": t, "s": np.r_[np.full(10, np.nan), np.full(40, 120.0)], "reason": np.r_[np.zeros(10), np.ones(40)],
                "prefab_uid": np.full(n, 7, dtype=np.uint64), "number": np.zeros(n), "path_id": np.ones(n)}
        assist = {"t": t, "lane_path_id": np.ones(n), "lane_s_m": np.full(n, 105.0), "truck_front_m": np.full(n, 5.3),
                  "truck_rear_m": np.full(n, -2.5)}
        veh = {"t": t, "speed": np.full(n, 12.0)}
        found = [x for x in dt.stops(signals(stop=stop, assist=assist, vehicle=veh)) if x["kind"] == "late_stop"]
        self.assertEqual(len(found), 1)
        self.assertIn("8.2 m", found[0]["evidence"])  # front bumper 120 - (105 + 6.8) = 8.2 m at 12 m/s

    def test_lane_change_withdrawn_and_cross_check(self):
        """차로 변경 요청 철회와 실제 중단 기록 대조"""
        sys.path.insert(0, str(ROOT / "apps" / "audit"))
        import audit
        logs = dt.Logs(drive=al.parse_drive_log(lines(
            "11:14:22.531 Lane change to the left waits: that lane leaves this one within the lane change\n"
            "11:14:23.297 Lane change to the left waits: no lane on that side\n"
            "11:14:23.606 Lane change request withdrawn\n")))
        found = audit.lane_change_logs(logs)
        self.assertEqual(len(found), 1)
        self.assertIn("no lane on that side", found[0]["evidence"])
        contact = dt.anomaly("contact", 1, T0, T0 + 1, "c", "e")
        col = dt.anomaly("collision", 2, T0 + 0.5, T0 + 0.6, "k", "감속 4.7 m/s², x")
        abort = dt.anomaly("lane_change_abort", 3, found[0]["t0"] + 0.2, found[0]["t0"] + 0.2, "차선 변경 중단(상태기계 Abort)", "")
        out = audit.cross_check([contact, col, abort] + found)
        self.assertEqual(contact["confidence"], "high")
        self.assertEqual(col["severity"], 1)
        self.assertNotIn(abort, out)


def context(**over):
    c = {"t": T0, "reason": "driver_brake", "detail": "", "kmh": 30.0, "armed_s": 20.0, "set_kmh": 50.0, "onsets": {},
         "collision": [], "blocked": [], "reverse_before": [], "reverse_after": [], "next_start": None, "next_set_kmh": math.nan,
         "divergence": None, "turn_after": math.nan, "lane_turn": math.nan, "remaining": 500.0, "remaining_min": 500.0,
         "end_reason": "distance_limit", "route": None, "mismatch": [], "route_off": [], "recalc": [], "recalc_after": [],
         "junction_notes": [], "lane_ends": [], "no_curves": [], "loop": [], "lane_change": [], "lane_change_logs": [],
         "blinker": 0, "late_stop": [], "stop_passed": [], "lead": [], "overspeed": [], "lcc_error": [], "yields": 0,
         "contact": [], "stops": [], "driver_throttle_s": 0.0, "limit_kmh": 50.0, "set_now_kmh": 50.0, "decision": "",
         "lcc_state": 1, "offset_max": 0.1, "offset_signed": 0.1, "speed_before": 30.0, "lat_accel": [], "route_error": "",
         "yard_no_job": False, "lane_far_m": math.nan, "no_steer": None, "capture": None, "lane_changes": [], "let_go": None}
    c.update(over)
    return c


class SiteEnds(unittest.TestCase):
    """P1-16: a lane ending at the route's end, a facility's entry or a ferry is no dead end chosen instead
    of the route; the evidence goes with it."""

    def test_verdicts(self):
        """종료 원인에 따른 이상 심각도 분류"""
        site = {"kind": "company", "name": "eolo_lines marseille"}
        sev, title, cause, conf = dt.site_end_verdict("route_end", site, True, 2.3, [(T0, T0 + 20)], (T0 + 25, 13.0))
        self.assertEqual(sev, 5)
        self.assertIn("route_end", title)
        self.assertIn("eolo_lines marseille", title)
        # The evidence's values: the lane end to the goal, the planner's destination stop, the route gone and where.
        for value in ("2.3 m", al.clock_text(T0), al.clock_text(T0 + 20), al.clock_text(T0 + 25), "13 m"):
            self.assertIn(value, cause)
        self.assertEqual(dt.site_end_verdict("ferry", {"kind": "ferry", "name": "porto_vec"}, True)[0], 5)
        self.assertEqual(dt.site_end_verdict("ferry", None, False)[0], 5)
        # A facility's entry with a route: the lane did not end at the route's end (2); without one, the default rule's.
        sev, _, cause, conf = dt.site_end_verdict("site_entry", site, True)
        self.assertEqual((sev, conf), (2, "medium"))
        self.assertEqual(dt.site_end_verdict("site_entry", site, True, main=False)[0], 3)
        self.assertEqual(dt.site_end_verdict("site_entry", None, False)[0], 5)

    def test_provider_classifies_the_route_end(self):
        """경로 제공 기록에서 도착과 막다른 길 구분"""
        follow = al.parse_follow_log(lines(
            "11:08:20.000 route: C:\\x\\follow-lane.route.json game revision 1, 16 prefabs\n"
            "11:08:30.000 prefab 399 4bdf5dad1c80001: the route ends; the lane ends 2.3 m from the route's end (100.0, 0.0), "
            "2.3 m from its goal (100.0, 0.0)\n"
            "11:08:30.001 end route_end at node 4bdf5dacaa80003 after 4bdf5dad1c80001, SCS (100.0, 8.8, -0.0)\n"
            '11:08:30.010 {"revision":2,"path_id":1,"updated":true,"reset":false,"end_reason":"route_end"}\n'
            "11:08:31.001 end road_end at node 5dd after 5ee, SCS (300.0, 8.8, -0.0)\n"
            '11:08:31.010 {"revision":3,"path_id":1,"updated":true,"reset":false,"end_reason":"road_end"}\n'
            "11:09:00.000 route: C:\\x\\follow-lane.route.json game revision 2, 0 prefabs, unavailable: no route\n"))
        t = T0 + np.arange(0, 60, 0.1)
        pose = {"t": t, "x": np.linspace(0, 98, len(t)), "y": np.zeros(len(t)), "yaw": np.zeros(len(t))}
        dest = (t >= T0 + 20) & (t < T0 + 45)
        stop = {"t": t, "s": np.where(dest, 100.0, np.nan), "reason": np.where(dest, 3.0, 0.0), "prefab_uid": np.zeros(len(t)),
                "number": np.zeros(len(t)), "path_id": np.ones(len(t))}
        found = dt.provider(signals(pose=pose, stop=stop), dt.Logs(follow=follow))
        site = [a for a in found if a["kind"] == "lane_end_site"]
        self.assertEqual(len(site), 1)
        self.assertEqual(site[0]["severity"], 5)
        self.assertIn("11:08:39.0", site[0]["cause"])   # the planner's destination stop from T0 + 20
        self.assertIn("11:09:00.0", site[0]["cause"])   # the game's route gone
        self.assertEqual(site[0]["end_reason"], "route_end")
        # A real dead end stays a lane end.
        dead = [a for a in found if a["kind"] == "lane_end"]
        self.assertEqual(len(dead), 1)

    def test_decision_state_only_where_the_drive_state_is_known(self):
        # The planner decides from T0, the relay's DriveState is recorded from T0 + 2.1 (the fifth drive's start).
        """차량 상태가 기록된 시점만 판단 상태 분석"""
        t = T0 + np.arange(0, 10, 0.1)
        behavior = {"t": t, "decision": np.array(["keep lane"] * len(t), dtype=object), "fsm_state": np.array(["Idle"] * len(t), dtype=object),
                    "fsm_note": np.array([""] * len(t), dtype=object)}
        td = T0 + np.arange(2.1, 10, 0.02)
        drive = {"t": td, "armed": np.ones(len(td), bool)}
        found = [a for a in dt.decisions(signals(behavior=behavior, drive=drive)) if a["kind"] == "decision_state"]
        self.assertEqual(found, [])
        # Known and off for over a second while the decision drives: still found.
        drive = {"t": t, "armed": t > T0 + 5}
        found = [a for a in dt.decisions(signals(behavior=behavior, drive=drive)) if a["kind"] == "decision_state"]
        self.assertEqual(len(found), 1)


class Reasons(unittest.TestCase):
    def test_pause_and_lane_end(self):
        """일시정지와 차로 끝 도달 구분"""
        self.assertEqual(dg.infer(context(reason="game_paused"))[0][2], "pause")
        self.assertEqual(dg.infer(context(reason="lane_end", end_reason="loop"))[0][2], "lane_end")

    def test_lane_end_at_the_route_end_and_the_autopilots_ends(self):
        """경로 종점과 자동 운전 종료의 선후 관계 분류"""
        top = dg.infer(context(reason="lane_end", end_reason="route_end", autopilot=True, detail="stopped at the lane end"))[0]
        self.assertEqual(top[2], "lane_end")
        top = dg.infer(context(reason="lane_end", end_reason="site_entry", autopilot=True,
                               detail="stopped at the lane's end (site_entry): parking brake set"))[0]
        self.assertEqual(top[2], "lane_end")
        self.assertEqual(dg.infer(context(reason="destination_arrived", detail="parking brake set"))[0][2], "arrived")
        top = dg.infer(context(reason="autopilot_start_failed", detail="not on a lane (x): drive onto the lane, then engage"))[0]
        self.assertEqual(top[2], "start_failed")
        self.assertIn("not on a lane", top[0])
        self.assertEqual(dg.infer(context(reason="autopilot_no_lane", detail="nobody steered (LCC off): stopped"))[0][2], "no_lane")
        self.assertEqual(dg.infer(context(reason="pad_button_off", lcc_state=3))[0][2], "pad_off")

    def test_collision_comes_first(self):
        """충돌 후 발생한 제어 해제보다 충돌 원인 우선"""
        col = dt.anomaly("collision", 1, T0 - 4, T0 - 3.8, "충돌 의심", "감속 15.8 m/s²")
        flip = dt.anomaly("route_flip", 2, T0 - 40, T0 - 39, "같은 prefab에서 경로 출구가 다른 출구로 바뀜(prefab 1)", "")
        late = dt.anomaly("route_off", 2, T0 + 5, T0 + 6, "after", "")
        top = dg.infer(context(collision=[col], route_off=[flip, late], reverse_after=[col]))[0]
        self.assertEqual(top[2], "collision")
        self.assertIn("prefab 1", top[0])
        self.assertNotIn("after", top[0])  # decided after the collision: not why it went there

    def test_diverged_with_route_and_without(self):
        """경로 자료 유무에 따른 이탈 진단 신뢰도 구분"""
        div = {"kind": "turned", "max_m": 60.0, "first": T0 + 2, "heading_deg": 90.0}
        off = dt.anomaly("route_off", 2, T0 - 100, T0 - 2, "차로가 경로를 벗어나는 곳(prefab 9)", "")
        self.assertEqual(dg.infer(context(divergence=div, lane_turn=0.0, turn_after=92.0, route_off=[off]))[0][2], "diverged_route")
        top = dg.infer(context(divergence=div, lane_turn=0.0, turn_after=92.0,
                               route={"revision": 5, "prefabs": 0, "unavailable": "no route"}))[0]
        self.assertEqual(top[2], "diverged")
        self.assertEqual(top[1], "high")

    def test_set_speed_change_and_curve_takeover(self):
        """설정 속도 변경과 곡선 진입 개입 구별"""
        top = dg.infer(context(reason="cruise_button_off", set_kmh=37.0, next_start=T0 + 5, next_set_kmh=91.0))[0]
        self.assertEqual(top[2], "set_speed")
        top = dg.infer(context(reason="driver_steering", onsets={"steering": {"start": T0 - 5, "lead_s": 5, "peak": -1.0}},
                               lane_turn=-39.0, turn_after=-43.0, divergence={"kind": "near", "max_m": 1.7, "first": None, "heading_deg": 2},
                               driver_throttle_s=7.0))[0]
        self.assertEqual(top[2], "curve_takeover")
        self.assertEqual(top[1], "medium")

    def test_unknown(self):
        """근거 부족 시 원인을 미상으로 유지"""
        self.assertEqual(dg.infer(context(onsets={"brake": {"start": T0, "lead_s": 0.0, "peak": 1.0}}))[0][2], "unknown")


# The yard drive of 2026-12-07 (bridge/recordings/20261207-021022-6a40681f, logs 20261207-021016): its log
# lines cut short and its recorded values.
T_YARD = datetime(2026, 12, 7, 2, 10, 22, tzinfo=al.KST).timestamp()
NO_LANE_1 = ("02:11:21.921 Disengaged: autopilot_no_lane (nobody steered (offset 2.25 m, heading error 0.144 rad from the lane; "
             "LCC takes it within 1.85 m of its centre and 0.1 rad): stopped, parking brake set) after 14.0 s at -0.0 km/h; last 2 s: "
             "driver throttle 0.00 brake 0.00 steering 0.00, LCC searching (searching 18 samples), speed set by set, lane path 8 revision 3, "
             "state age max 16 ms; 90 samples in C:\\x\\disengage.jsonl\n")
START_FAILED = ("02:10:42.574 Disengaged: autopilot_start_failed (not on a lane (lane file is 54010.850079 m from the truck, 0.000000 m ahead): "
                "drive onto the lane, then engage) after 2.9 s at -0.0 km/h; last 2 s: driver throttle 0.00 brake 0.00 steering 1.00, "
                "LCC searching (searching 19 samples), speed set by set, state age max 15 ms; 27 samples in C:\\x\\disengage.jsonl\n")
SECOND_NO_LANE = (
    "02:14:56.469 Lane file: took path 24 revision 9 from the main file (path 23 revision 11: Cannot open lane file C:\\x\\follow-lane.right.json)\n"
    "02:14:58.225 Lane change to the right done\n"
    "02:15:02.144 LCC: searching for a lane (offset 2.25921 m, heading error -0.00578812 rad, lane width 4.5 m)\n"
    "02:15:02.145 Autopilot: nobody steers (offset 2.26 m, heading error -0.006 rad from the lane; LCC takes it within 1.85 m of its centre "
    "and 0.1 rad) at 54 km/h: no throttle\n"
    "02:15:03.146 Autopilot: nobody steers for 1.0 s (offset 2.24 m, heading error -0.001 rad from the lane; LCC takes it within 1.85 m of "
    "its centre and 0.1 rad): braking to a stop from 54 km/h\n"
    "02:15:07.164 Autopilot: stopped without steering (offset 2.26 m, heading error -0.006 rad from the lane; LCC takes it within 1.85 m of "
    "its centre and 0.1 rad)\n"
    "02:15:08.222 Disengaged: autopilot_no_lane (nobody steered (offset 2.26 m, heading error -0.006 rad from the lane; LCC takes it within "
    "1.85 m of its centre and 0.1 rad): stopped, parking brake set) after 197.0 s at -0.0 km/h; last 2 s: driver throttle 0.00, "
    "LCC searching (searching 18 samples); 90 samples in C:\\x\\disengage.jsonl\n"
    "02:15:22.512 LCC: steering; merging over 24.3374 m from 0.844925 m\n")


def yard_lines(text):
    return al.parse_log(text, T_YARD)


def clock(hms):
    return al.log_time(tuple(hms.split(":")), T_YARD)


class YardDrive(unittest.TestCase):
    def test_disengaged_lines_with_parentheses_in_the_detail(self):
        """괄호가 포함된 제어 해제 사유 복원"""
        d = al.parse_drive_log(yard_lines(
            "02:10:39.563 Driving armed; owner=speed-1, epoch=1, axes=7, autopilot at the limit +9 %, at most 90 km/h. The pad's LB+RT "
            "or the cruise control button disengages.\n"
            "02:20:52.084 Yard mode armed; owner=speed-1, epoch=8, axes=7; couple. The pad's LB+RT cancels (stop, parking brake).\n"
            + START_FAILED + NO_LANE_1))
        self.assertEqual([x["reason"] for x in d["disengaged"]], ["autopilot_start_failed", "autopilot_no_lane"])
        self.assertEqual([x["armed_s"] for x in d["disengaged"]], [2.9, 14.0])
        self.assertTrue(d["disengaged"][1]["detail"].endswith("stopped, parking brake set"))
        self.assertEqual(al.lane_far_m(d["disengaged"][0]["detail"]), 54010.850079)
        # Both armed lines are session starts, without a set speed.
        self.assertEqual([round(t - T_YARD, 3) for t, _ in d["armed"]], [17.563, 630.084])
        self.assertTrue(all(math.isnan(v) for _, v in d["armed"]))

    def test_lcc_capture_range(self):
        """차로 유지 제어의 초기 횡편차 허용 범위 확인"""
        cap = al.lcc_capture(al.parse_drive_log(yard_lines(NO_LANE_1))["disengaged"][0]["detail"])
        self.assertEqual((cap["offset_m"], cap["heading_rad"], cap["within_m"], cap["within_rad"]), (2.25, 0.144, 1.85, 0.1))
        self.assertEqual(cap["outside"], ["offset", "heading"])
        cap = al.lcc_capture("LCC: searching for a lane (offset 2.25921 m, heading error -0.00578812 rad, lane width 4.5 m) "
                             "Autopilot: nobody steers (offset 2.26 m, heading error -0.006 rad from the lane; LCC takes it within 1.85 m "
                             "of its centre and 0.1 rad) at 54 km/h: no throttle")
        self.assertEqual(cap["offset_m"], 2.25921)
        self.assertEqual(cap["outside"], ["offset"])

    def test_lane_file_changes_and_no_steer_episode(self):
        """차로 파일 변경과 조향 공백 시간 구분"""
        ev = al.parse_drive_log(yard_lines(SECOND_NO_LANE + "02:11:18.313 Lane file: Lane file belongs to another path; keeping path 1 "
                                           "revision 1 (941 m left, distance_limit)\n02:11:19.711 junction 456b66b0d36c382b: the lane was "
                                           "replaced during the wide turn; following the new lane as is\n"))["events"]
        ev.sort(key=lambda e: e[0])
        changes = al.lane_file_changes(ev, clock("02:15:02.144") - 8.0, clock("02:15:02.144") + 2.0)
        self.assertEqual([(round(t - T_YARD, 3), k) for t, k, _ in changes], [(274.469, "took")])
        changes = al.lane_file_changes(ev, clock("02:11:19.075") - 8.0, clock("02:11:19.075") + 2.0)
        self.assertEqual([k for _, k, _ in changes], ["other_path", "wide_turn"])
        eps = al.no_steer_episodes(ev)
        self.assertEqual(len(eps), 1)
        self.assertEqual((eps[0]["start"], eps[0]["braking"], eps[0]["end"]),
                         (clock("02:15:02.145"), clock("02:15:03.146"), clock("02:15:08.222")))

    def test_jsonl_disengagements_missing_from_drive_log(self):
        """주행 로그에서 빠진 해제 사건을 별도 기록에서 복원"""
        jsonl = [{"event": "disengaged", "reason": "autopilot_start_failed", "time": "2026-12-07T02:10:42.573",
                  "session_start": "2026-12-07T02:10:39.517", "armed_s": 2.9, "detail": "not on a lane (lane file is 54010.850079 m "
                  "from the truck, 0.000000 m ahead): drive onto the lane, then engage"},
                 {"event": "disengaged", "reason": "pad_button_off", "time": "2026-12-07T02:10:46.046",
                  "session_start": "2026-12-07T02:10:43.474", "armed_s": 2.4, "detail": ""}]
        drive = al.parse_drive_log(yard_lines(
            "02:10:39.563 Driving armed; owner=speed-1, epoch=1, axes=7, autopilot at the limit +9 %, at most 90 km/h.\n"
            "02:10:43.520 Driving armed; owner=speed-1, epoch=2, axes=7, autopilot at the limit +9 %, at most 90 km/h.\n"
            "02:10:46.047 Disengaged: pad_button_off after 2.4 s at -0.0 km/h; last 2 s: driver throttle 0.00; 23 samples in x\n"))
        for e in jsonl:
            e["_t"] = dg.iso_local(e["time"])
        self.assertEqual([e["reason"] for e in al.unmatched_disengagements(jsonl, [d["t"] for d in drive["disengaged"]])],
                         ["autopilot_start_failed"])
        ss = dg.sessions(signals(), dt.Logs(drive=drive, disengage=jsonl))
        self.assertEqual([(s["reason"], s["end"] is not None) for s in ss],
                         [("autopilot_start_failed", True), ("pad_button_off", True)])
        self.assertEqual(round(ss[0]["start"] - T_YARD, 3), 17.517)

    def test_decelerations_the_brake_does_not_explain(self):
        # 02:15:04.0: 34.8 m/s^2 with the brake at 0.25; 02:15:05-07 the autopilot's stop held 2.5-2.7 m/s^2 at 0.25;
        # 02:18:31.4: 70.5 m/s^2 into the barrier with the brake at 0.02.
        """제동 입력으로 설명되지 않는 감속 검출"""
        self.assertEqual(list(dt.unexplained_decel([34.8, 2.7, 70.5], [0.25, 0.25, 0.02])), [True, False, True])

    def test_closed_barrier_ahead_of_the_bumper(self):
        # 02:18:31.384: the truck's pose, the front bumper 4.66 m ahead of it, and the five barriers of that moment's
        # SemaphoreState (all prefab_uid 0, number 0); the first one opening (2) since 02:18:30.90, closed (1) before.
        """앞범퍼 앞의 닫힌 차단기와 상태 변화 추적"""
        x, y, yaw, front = -1964.6790093170766, 8324.937457768965, -1.5704264137091128, 4.657975077629089
        bars = [(-1962.507, 8319.137, 2), (-1945.328, 8396.718, 1), (-1950.129, 8401.102, 1), (-1921.845, 8525.371, 1), (-1917.46, 8530.172, 1)]
        items = [{"kind": 2, "state": st, "x": bx, "y": by, "prefab_uid": 0, "number": 0} for bx, by, st in bars]
        hits = al.barriers_ahead(x, y, yaw, front, items, 8.0, 3.0, 6.0)
        self.assertEqual(len(hits), 1)
        self.assertEqual((hits[0]["x"], hits[0]["y"]), (-1962.507, 8319.137))
        self.assertAlmostEqual(hits[0]["along"], 1.14, places=2)
        self.assertAlmostEqual(hits[0]["side"], 2.17, places=2)
        # Open, it is no cause; 40 m back up the road, it is out of reach.
        self.assertEqual(al.barriers_ahead(x, y, yaw, front, [dict(items[0], state=3)], 8.0, 3.0, 6.0), [])
        self.assertEqual(al.barriers_ahead(x, y + 40.0, yaw, front, items, 8.0, 3.0, 6.0), [])
        times = [T_YARD + k for k in (488.84, 489.35, 489.88, 490.38, 490.90, 491.41)]
        self.assertEqual(al.state_changes(times, [1, 1, 1, 1, 2, 2]), [(times[4], 1, 2)])

    def test_barrier_at_a_collision(self):
        """충돌 시각에 가장 가까운 차단기 상태 연결"""
        ts = T_YARD + np.array([488.38, 488.90, 489.41])
        bx, by = [-1962.507, -1945.328], [8319.137, 8396.718]
        sema = {"t": ts, "off": np.array([0, 2, 4, 6]), "prefab_uid": np.zeros(6, dtype=np.uint64), "number": np.zeros(6),
                "kind": np.full(6, 2.0), "x": np.array(bx * 3), "y": np.array(by * 3), "state": np.array([1, 1, 2, 1, 2, 1], dtype=float)}
        tc = T_YARD + 489.384
        pose = {"t": np.array([tc]), "x": np.array([-1964.6790093170766]), "y": np.array([8324.937457768965]),
                "yaw": np.array([-1.5704264137091128])}
        assist = {"t": np.array([tc]), "truck_front_m": np.array([4.657975077629089])}
        b = dt.barrier_at(signals(semaphores=sema, pose=pose, assist=assist), tc)
        self.assertEqual((b["x"], int(b["state"])), (-1962.507, 2))
        self.assertEqual(b["changes"], [(float(ts[1]), 1, 2)])

    def test_findings_while_nobody_steers(self):
        """조향 주체가 없는 동안의 이상 사건 표시"""
        ep = {"start": clock("02:15:02.145"), "end": clock("02:15:08.222"), "braking": clock("02:15:03.146"),
              "line": "Autopilot: nobody steers (offset 2.26 m, heading error -0.006 rad from the lane; LCC takes it within 1.85 m of its "
                      "centre and 0.1 rad) at 54 km/h: no throttle"}
        lat = dt.anomaly("lateral_accel", 1, clock("02:14:59.9"), clock("02:15:02.6"), "a", "최대 14.1 m/s²")
        col = dt.anomaly("collision", 1, clock("02:15:04.0"), clock("02:15:04.1"), "c", "감속 34.8 m/s²")
        stop = dt.anomaly("hard_decel", 3, clock("02:15:04.6"), clock("02:15:07.0"), "d", "최대 2.8 m/s²")
        before = dt.anomaly("lcc_error", 2, clock("02:15:01.3"), clock("02:15:02.1"), "e", "최대 2.22 m")
        later = dt.anomaly("collision", 1, clock("02:18:31.3"), clock("02:18:31.5"), "b", "감속 70.5 m/s²")
        # The game's damage of the same drive: tractor +0.961% at 02:15:03.8 (nobody steered), +1.143% at 02:15:01.8 (before).
        hit = dt.anomaly("damage", 1, clock("02:15:03.8"), clock("02:15:03.8"), "h", "트랙터 +0.961%")
        hit_before = dt.anomaly("damage", 1, clock("02:15:01.8"), clock("02:15:01.8"), "h", "트랙터 +1.143%")
        dt.no_steer([lat, col, stop, before, later, hit, hit_before], [ep], T_YARD + 1000)
        self.assertEqual([a.get("no_steer") for a in (lat, col, stop, before, later, hit, hit_before)],
                         [ep["start"]] * 3 + [None, None, ep["start"], None])
        self.assertIn(al.clock_text(ep["start"]), col["cause"])
        self.assertIn(al.clock_text(ep["braking"]), stop["cause"])

    def test_reasons_of_the_autopilots_releases(self):
        """자동 운전이 해제된 원인별 우선순위 확인"""
        top = dg.infer(context(reason="autopilot_start_failed", yard_no_job=True, lane_far_m=54010.850079,
                               detail="not on a lane (lane file is 54010.850079 m from the truck, 0.000000 m ahead)"))[0]
        self.assertEqual((top[1], top[2]), ("high", "start_failed"))
        self.assertIn("54011 m", top[0])
        go = clock("02:15:02.144")
        ep = {"start": clock("02:15:02.145"), "end": clock("02:15:08.222"), "braking": clock("02:15:03.146"), "line": ""}
        cap = al.lcc_capture("offset 2.25921 m, heading error -0.00578812 rad; LCC takes it within 1.85 m of its centre and 0.1 rad")
        took = (clock("02:14:56.469"), "took", "Lane file: took path 24 revision 9 from the main file")
        col = dt.anomaly("collision", 1, clock("02:15:04.0"), clock("02:15:04.1"), "c", "감속 34.8 m/s²; x")
        c = context(reason="autopilot_no_lane", t=clock("02:15:08.222"), no_steer=ep, let_go=go, capture=cap,
                    lane_changes=[took], collision=[col])
        cands = dg.infer(c)
        # The lane file changed 5.7 s before LCC let go: the swap, less sure than one within 3 s; the collision folded in.
        self.assertEqual((cands[0][1], cands[0][2]), ("medium", "no_lane_swap"))
        for value in ("-5.7 s", "2.26 m", "1.85 m", al.clock_text(col["t0"]), "34.8 m/s²"):
            self.assertIn(value, cands[0][0])
        self.assertEqual(cands[1][2], "collision")
        other = (clock("02:11:18.313"), "other_path", "Lane file: Lane file belongs to another path")
        top = dg.infer(dict(c, let_go=clock("02:11:19.075"), lane_changes=[other], collision=[]))[0]
        self.assertEqual((top[1], top[2]), ("high", "no_lane_swap"))
        self.assertEqual(dg.infer(dict(c, lane_changes=[], collision=[]))[0][2], "no_lane")

    def test_curve_entered_too_fast(self):
        # The bag's AssistState and VehicleState before LCC let go at 02:15:02.144: on path 24 (the route's loop ramp)
        # at 16-17 m/s against an ACC target of 7-9 m/s, the deceleration target only -0.55 to -0.66 m/s^2.
        """곡선 진입 속도가 과도한 상황 검출"""
        times = [clock(h) for h in ("02:14:59.0", "02:14:59.5", "02:15:00.1", "02:15:00.5", "02:15:01.1", "02:15:01.5", "02:15:02.1")]
        assist = {"t": np.array(times), "target_speed_mps": np.array([8.9, 8.4, 8.0, 7.5, 7.0, 7.2, 8.0]),
                  "accel_target_mps2": np.array([-0.55, -0.55, -0.59, -0.61, -0.62, -0.66, -0.27]),
                  "lane_curvature": np.array([-0.0014, -0.0054, -0.0156, -0.0283, -0.042, -0.0386, -0.0309])}
        veh = {"t": np.array(times), "speed": np.array([17.1, 16.9, 16.7, 16.5, 16.2, 16.0, 15.2])}
        fast = dg.curve_entry(signals(assist=assist, vehicle=veh), clock("02:15:02.144"))
        self.assertEqual((fast["v_mps"], fast["target_mps"]), (16.2, 7.0))
        self.assertEqual(fast["accel_min"], -0.66)
        took = (clock("02:14:56.469"), "took", "Lane file: took path 24 revision 9 from the main file")
        ep = {"start": clock("02:15:02.145"), "end": clock("02:15:08.222"), "braking": clock("02:15:03.146"), "line": ""}
        c = context(reason="autopilot_no_lane", t=clock("02:15:08.222"), no_steer=ep, let_go=clock("02:15:02.144"),
                    lane_changes=[took], curve_entry=fast)
        top = dg.infer(c)[0]
        self.assertEqual((top[1], top[2]), ("high", "no_lane_fast"))
        for value in ("16.2 m/s", "7.0 m/s", "-0.66"):
            self.assertIn(value, top[0])
        # At the ACC's target speed the lane file change stays the reason.
        slow = dict(fast, over_mps=0.5)
        self.assertEqual(dg.infer(dict(c, curve_entry=slow))[0][2], "no_lane_swap")
        # A lane file replaced as LCC let go (03:34:57.539 and 03:34:57.587 in bag 20261207-030828) stays the reason.
        wide = (dclock("03:34:57.587"), "wide_turn", "junction 57e4c2e911330001: the lane was replaced during the wide turn")
        top = dg.infer(dict(c, let_go=dclock("03:34:57.539"), lane_changes=[wide]))[0]
        self.assertEqual((top[1], top[2]), ("high", "no_lane_swap"))
        self.assertIn("16.2 m/s", top[0])


# The destination drive of 2026-12-07 (logs bridge/recordings/logs/20261207-025734, bags 20261207-025741-3ede7dc0
# and 20261207-030828-b303b1c8): its log lines cut short and its recorded values.
T_DEST = datetime(2026, 12, 7, 3, 0, 0, tzinfo=al.KST).timestamp()
BAG_0308 = (datetime(2026, 12, 7, 3, 8, 31, 400000, tzinfo=al.KST).timestamp(),
            datetime(2026, 12, 7, 3, 39, 19, 100000, tzinfo=al.KST).timestamp())
DEST_SESSIONS = (
    "02:57:51.208 Driving armed; owner=speed-1, epoch=10, axes=7, autopilot at the limit +9 %, at most 90 km/h.\n"
    "03:00:03.998 Disengaged: lane_end (stopped at the lane's end (distance_limit): parking brake set) after 132.7 s at 0.0 km/h; "
    "last 2 s: driver throttle 0.00 brake 0.00 steering 0.00, LCC steering, lead 4.8 m, speed set by lane_end, lane path 78 revision 17; "
    "90 samples in x\n"
    "03:00:13.454 Driving armed; owner=speed-1, epoch=11, axes=7, autopilot at the limit +9 %, at most 90 km/h.\n"
    "03:00:40.507 Disengaged: game_paused (relay) after 26.6 s at 19.8 km/h; last 2 s: driver throttle 0.00, lane path 1 revision 3; 89 samples in x\n"
    "03:08:43.454 Driving armed; owner=speed-1, epoch=12, axes=7, autopilot at the limit +9 %, at most 90 km/h.\n"
    "03:11:49.134 Disengaged: driver_brake after 185.6 s at 45.1 km/h; last 2 s: driver throttle 0.00; 90 samples in x\n"
    "03:37:26.318 Yard mode armed; owner=speed-1, epoch=19, axes=7; park. The pad's LB+RT cancels (stop, parking brake).\n"
    "03:37:29.314 Disengaged: yard_cancelled (cancelled by the start button) after 2.9 s at -0.0 km/h; last 2 s: driver throttle 0.00, "
    "LCC off; 27 samples in x\n")
YARD_PARK = (
    "03:37:33.816 Yard mode armed; owner=speed-1, epoch=20, axes=7; park. The pad's LB+RT cancels (stop, parking brake).\n"
    "03:37:33.817 Yard park: cancelled -> planning (planning park)\n"
    "03:37:35.483 Yard: plan 8 (park) ready in 1628 ms: spot 6 medium, 86.4 m, 1 change(s) of direction\n"
    "03:37:35.483 Yard park: planning -> executing (driving the park plan 8 (spot 6 medium))\n"
    "03:38:13.013 Maneuver: gear 3: pressing gearreverse\n"
    "03:39:00.087 Maneuver done: at the goal\n"
    "03:39:01.763 Yard: attach pressed at 2472.5 s to drop the trailer; the check point 0.21 m, 0.2 deg from the spot "
    "(the game's check 1.2 m, 10 deg)\n"
    "03:39:05.009 Yard park: wait_delivery -> done (delivered (delivered_spot 2, no job.delivered yet))\n"
    "03:39:05.009 Yard mode ended: park done (delivered (delivered_spot 2, no job.delivered yet)), parking brake on: control released\n"
    "03:39:05.011 Disengaged: yard_done (delivered (delivered_spot 2, no job.delivered yet)) after 91.2 s at -0.0 km/h; last 2 s: "
    "driver throttle 0.00, LCC off; 90 samples in x\n")
# /ets2/planning/yard_status at 03:39:00.680 (its exec, parking, runtime, state, target, task, reason and yard).
YARD_STATUS_END = (
    '{"exec":{"attach_ahead_m":null,"attach_lateral_m":null,"attach_tries":0,"attach_yaw_rad":null,"cusps":1,'
    '"end_lat_m":-0.02149300871510451,"end_long_m":-0.17458225535048455,"end_yaw_rad":0.003548287892748636,"hitch_error_rad":0.0,'
    '"lateral_m":0.0,"parked":false,"phase":"done","plan_id":8,"presses":{"attach":0,"engine":0,"gear_reverse":1,"gear_up":0,'
    '"parking_brake":1},"reason":"at the goal","remaining_m":0.0,"replan":false,"replans":0,"segment":1,"segments":2,"source":1,'
    '"state":"parking","uncoupled":false,"yaw_error_rad":0.0},"parking":{"distance_m":0.2057125178509137,"in_spot":true,'
    '"in_spot_s":2.8967263999998067,"reparks":0,"yaw_deg":0.20317317471918092},"runtime":{"activation":0,"activation_name":"unnamed",'
    '"attach_disabled":false,"auto_park_used":false,"coupling_read":true,"coupling_state":"coupled","delivered_spot":0,'
    '"detach_disabled":false,"hud_read":true,"job_flags_read":true,"legs_fraction":1.0,"marker_read":true,"parking_marker":"green"},'
    '"state":"executing","target":{"difficulty":"medium","kind":"spot","label":"spot 6 medium","selected":"medium","spot":6,'
    '"x":-20048.9766,"y":9120.4961,"yaw":2.078076},"task":"park","reason":"driving the park plan 8 (spot 6 medium)",'
    '"yard":{"by":"spot","city":"rotterdam","company":"posped","file":"posped_rotterdam_574dcc16199103a9.json","game_version":"1.62.3.3"}}')
JUNCTION = (
    "03:09:58.804 turn 456b66b0b4ec1422: wait at s 1402, no gap within 30 s: vehicle 2400661444160 (another junction curve, launch "
    "from standing, in 5.2-7.0 s, margin 2.0 s)\n"
    "03:09:58.914 turn 456b66b0b4ec1422: vehicle 2400661444160 standing 15.8 s 6 m before the space, nothing ahead of it: creeping to "
    "s 1403 at 1.0 m/s\n"
    "03:09:59.242 turn 456b66b0b4ec1422: vehicle 2400661444160 moved during the creep: waiting again (creep 1 of 3)\n"
    "03:10:03.925 turn 456b66b0b4ec1422: wait at s 1402 for vehicle 2385309754352 (another junction curve, heading, in 22.5-29.0 s, "
    "margin 5.5 s; the truck there 3.9-8.1 s)\n"
    "03:10:10.593 Speed set by conflict 4 km/h (was lead)\n"
    "03:10:11.682 turn 456b66b0b4ec1422: wait at s 1402, no gap within 30 s: vehicle 2397335456864 (another junction curve, launch "
    "from standing, in 3.5-5.8 s, margin 1.7 s)\n"
    "03:10:11.788 turn 456b66b0b4ec1422: vehicle 2397335456864 standing 9.1 s 4 m before the space, nothing ahead of it: creeping to "
    "s 1403 at 1.0 m/s\n"
    "03:10:15.481 turn 456b66b0b4ec1422: at the creep's end, vehicle 2397335456864 still standing\n"
    "03:10:17.055 turn 456b66b0b4ec1422: wait at s 1403 for vehicle 2385309773072 (another junction curve, heading, in 4.5-6.2 s, "
    "margin 1.9 s; the truck there 1.5-7.1 s)\n"
    "03:10:22.163 turn 456b66b0b4ec1422: vehicle 2397335456864 standing 19.5 s 4 m before the space, nothing ahead of it: creeping to "
    "s 1404 at 1.0 m/s\n"
    "03:10:24.959 turn 456b66b0b4ec1422: vehicle 2397335456864 stayed standing 1.6 s after the creep: it yields, going\n"
    "03:10:25.973 Speed set by junction 456b66b0b4ec1422 19 km/h (was conflict)\n"
    "03:10:33.958 turn 456b66b0b4ec1422: lane as is stays in its lane\n"
    "03:10:33.958 turn 456b66b0b4ec1422: vehicle 2397335456864 moved before the truck was in the space: waiting again (creep 2 of 3)\n"
    "03:10:33.972 Speed set by emergency (stop_line) (was junction)\n"
    "03:10:34.067 turn 456b66b0b4ec1422: vehicle 2397335456864 gone, leaving in 0.5 s (waited 0.0 s)\n")
BARRIER_STOP = ("03:35:45.161 Stop in force: barrier 574dcc14aa1103b7:0 at s=623.9, 149.5 m ahead at 45.3 km/h, needs 0.5 m/s^2 "
                "(barrier state unknown)\n"
                "03:36:19.966 Stop in force: destination at s=766.9, 141.0 m ahead at 9.9 km/h, needs 0.0 m/s^2 (destination)\n"
                "03:00:35.668 Stop in force: none (was traffic_light)\n")
# follow.log's status lines of the 02:57 bag (path 1 only) and drive.log's line on the path drive_speed used.
FOLLOW_0257 = (
    '02:57:58.295 {"revision":1,"path_id":1,"updated":true,"reset":true,"end_reason":"distance_limit","left_path_id":null,"right_path_id":2}\n'
    '02:58:55.266 {"revision":2,"path_id":1,"updated":true,"reset":false,"end_reason":"distance_limit","left_path_id":null,"right_path_id":null}\n'
    '02:59:42.375 {"revision":3,"path_id":1,"updated":true,"reset":false,"end_reason":"distance_limit","left_path_id":null,"right_path_id":22}\n')
DRIVE_0257 = ("02:59:43.200 Stop point: s=1064.17 on path 1 (also s=354.472 on path 22) (traffic light 456b66b0e8ac09f8:3)\n"
              "02:59:43.528 Speed set by lane end in 133 m (path 78 revision 17, distance_limit) (was set)\n")


def dest_lines(text):
    return al.parse_log(text, T_DEST)


def dclock(hms):
    return al.log_time(tuple(hms.split(":")), T_DEST)


class DestinationDrive(unittest.TestCase):
    def test_only_the_recordings_window_counts(self):
        """녹화 구간 밖 로그를 사건 수에서 제외"""
        drive = al.parse_drive_log(dest_lines(DEST_SESSIONS))
        ss = dg.sessions(signals(), dt.Logs(drive=drive))
        kept, outside = dg.in_window(ss, *BAG_0308)
        # The 03:00:03.9 lane_end and the 03:00:40.5 pause belong to the 02:57 bag.
        self.assertEqual(outside, 2)
        self.assertEqual([s["reason"] for s in kept], ["driver_brake", "yard_cancelled"])
        late = dt.anomaly("state_age", 4, dclock("03:00:40.191"), dclock("03:00:40.191"), "x", "Game state late")
        stop = dt.anomaly("unexplained_stop", 2, dclock("03:09:54.4"), dclock("03:10:13.3"), "x", "")
        self.assertEqual(dt.in_bag([late, stop], *BAG_0308), ([stop], 1))

    def test_yard_sessions_leave_out_the_road_checks(self):
        """야드 작업 중 일반 도로 전용 진단 제외"""
        drive = al.parse_drive_log(dest_lines(DEST_SESSIONS + YARD_PARK))
        ss = dg.sessions(signals(), dt.Logs(drive=drive))
        self.assertEqual([s["yard"] for s in ss], [False, False, False, True, True])
        windows = dg.yard_windows(ss, BAG_0308[1])
        self.assertEqual([(round(a - T_DEST, 3), round(b - T_DEST, 3)) for a, b in windows], [(2246.318, 2249.314), (2253.816, 2345.011)])
        found = [dt.anomaly("lane_lost", 2, dclock("03:37:36.7"), dclock("03:39:04.9"), "a", ""),
                 dt.anomaly("reverse", 2, dclock("03:38:15.9"), dclock("03:38:59.7"), "b", ""),
                 dt.anomaly("decision_state", 3, dclock("03:37:33.8"), dclock("03:39:05.3"), "c", ""),
                 dt.anomaly("decision_state", 3, dclock("03:37:26.3"), dclock("03:37:29.2"), "d", ""),
                 dt.anomaly("collision", 1, dclock("03:38:20.0"), dclock("03:38:20.1"), "e", ""),
                 dt.anomaly("lane_lost", 2, dclock("03:35:00.0"), dclock("03:35:04.0"), "f", "")]
        kept, dropped = dt.outside_yard(found, windows)
        self.assertEqual([a["title"] for a in kept], ["e", "f"])
        self.assertEqual([a["title"] for a in dropped], ["a", "b", "c", "d"])

    def test_yard_lines_and_status(self):
        """야드 상태와 작업 종류 복원"""
        ev = al.parse_drive_log(dest_lines(YARD_PARK))["events"]
        y = al.yard_log(ev, dclock("03:37:33.816"), dclock("03:39:05.011"))
        self.assertEqual(y["task"], "park")
        self.assertEqual(y["plans"], [{"id": 8, "kind": "park", "label": "spot 6 medium", "length_m": 86.4, "cusps": 1}])
        self.assertTrue(y["check"].startswith("the check point 0.21 m, 0.2 deg from the spot"))
        self.assertTrue(y["ended"].startswith("park done (delivered"))
        self.assertEqual(y["reverse_presses"], 1)
        row = al.yard_status_row(json.loads(YARD_STATUS_END))
        self.assertEqual((row["state"], row["task"], row["target"], row["spot"], row["yard"]),
                         ("executing", "park", "spot 6 medium", 6.0, "posped rotterdam"))
        self.assertEqual((row["park_dist_m"], row["park_yaw_deg"], row["in_spot"]), (0.2057125178509137, 0.20317317471918092, 1.0))
        self.assertEqual((row["end_lat_m"], row["end_long_m"], row["cusps"], row["marker"]), (-0.02149300871510451, -0.17458225535048455, 1.0, "green"))
        self.assertTrue(math.isnan(al.yard_status_row({"exec": None})["end_lat_m"]))

    def test_a_stop_at_a_junction_yield_is_explained(self):
        """교차로 양보를 위한 정차의 원인 설명"""
        ev = al.parse_drive_log(dest_lines(JUNCTION))["events"]
        w = al.junction_wait(ev, dclock("03:10:00.4"), dclock("03:10:25.9"))
        self.assertEqual(w["prefabs"], ["456b66b0b4ec1422"])
        self.assertEqual(w["vehicles"], ["2385309754352", "2397335456864", "2385309773072"])
        self.assertEqual((w["waits"], w["no_gap"], w["creeps"], w["conflict_kmh"]), (3, 1, 2, [4.0]))
        self.assertIn("it yields, going", w["went"])
        self.assertEqual(w["meets"], ["another junction curve"])
        stop = dt.anomaly("unexplained_stop", 2, dclock("03:10:15.4"), dclock("03:10:23.9"), "이유 없이 섬(ACC 켜짐)", "")
        dt.explain_stops([stop], dt.Logs(drive=al.parse_drive_log(dest_lines(JUNCTION))))
        self.assertEqual((stop["kind"], stop["severity"], stop["confidence"]), ("junction_wait", 3, "high"))
        self.assertIn("456b66b0b4ec1422", stop["title"])
        self.assertIn("2397335456864", stop["evidence"])
        # No wait line around it: it stays unexplained.
        other = dt.anomaly("unexplained_stop", 2, dclock("03:20:00.0"), dclock("03:20:05.0"), "x", "")
        dt.explain_stops([other], dt.Logs(drive=al.parse_drive_log(dest_lines(JUNCTION))))
        self.assertEqual(other["kind"], "unexplained_stop")

    def test_emergency_on_the_wait_line(self):
        """양보선에서 발생한 긴급 정지의 맥락 구분"""
        ev = al.parse_drive_log(dest_lines(JUNCTION))["events"]
        e = al.emergency_cause(ev, dclock("03:10:33.9"))
        self.assertEqual(e["what"], "stop_line")
        self.assertTrue(any("waiting again (creep 2 of 3)" in b for _, b in e["before"]))
        self.assertTrue(any("2397335456864 gone, leaving in 0.5 s" in b for _, b in e["after"]))
        self.assertIsNone(al.emergency_cause(ev, dclock("03:10:20.0")))

    def test_stop_for_a_barrier_of_unknown_state(self):
        """상태를 알 수 없는 차단기 앞 정지 진단"""
        stops = al.parse_planner_log(dest_lines(BARRIER_STOP))["stops"]
        stops.sort(key=lambda x: x[0])
        d = stops[1][1]
        self.assertEqual((d["kind"], d["key"], d["s"], d["ahead_m"], d["kmh"], d["unknown"]),
                         ("barrier", "574dcc14aa1103b7:0", 623.9, 149.5, 45.3, True))
        self.assertEqual((stops[0][1]["kind"], stops[0][1]["was"]), ("none", "traffic_light"))
        held = al.stop_in_force_at(stops, dclock("03:36:17.128"))
        self.assertEqual(held[1]["key"], "574dcc14aa1103b7:0")
        self.assertEqual(al.stop_in_force_at(stops, dclock("03:36:20.0"))[1]["kind"], "destination")
        self.assertIsNone(al.stop_in_force_at(stops, dclock("03:05:00.0")))
        # drive.log's speed lines: 0.598 m/s at 03:36:06.526, 0.004 m/s at 03:36:07.529 and standing to 03:36:16.678.
        times = [dclock(h) for h in ("03:36:05.514", "03:36:06.526", "03:36:07.529", "03:36:08.557", "03:36:12.634", "03:36:16.678")]
        veh = {"t": np.array(times), "speed": np.array([0.653366, 0.598391, 0.00386299, -0.00101402, 0.000239594, -2.32296e-05])}
        stand = dt.standing_before(signals(vehicle=veh), dclock("03:36:17.128"))
        self.assertTrue(dclock("03:36:17.128") - dclock("03:36:07.529") <= stand <= dclock("03:36:17.128") - dclock("03:36:06.526"))
        passed = dt.anomaly("stop_passed", 2, dclock("03:36:04.3"), dclock("03:36:19.8"), "정지선을 넘음(차단기 574dcc14aa1103b7:0)", "0.5 m")
        top = dg.infer(context(t=dclock("03:36:17.128"), stop_unknown=held, stand_s=stand, stop_passed=[passed]))
        self.assertEqual((top[0][1], top[0][2]), ("high", "stop_unknown"))
        self.assertEqual(top[1][2], "late_stop")
        self.assertEqual(dg.infer(context(stop_unknown=held, stand_s=1.0, stop_passed=[passed]))[0][2], "late_stop")

    def test_drive_on_a_path_the_provider_does_not_have(self):
        """제공되지 않은 경로를 제어기가 추종하는 상황 검출"""
        follow = al.parse_follow_log(dest_lines(FOLLOW_0257))
        drive = al.parse_drive_log(dest_lines(DRIVE_0257))
        # The 02:57 bag: drive_speed on path 78 from its arming at 02:57:51.2 to the lane end at 03:00:04.0.
        t = np.arange(dclock("02:57:51.2"), dclock("03:00:04.0"), 0.1)
        assist = {"t": t, "lane_path_id": np.full(len(t), 78), "lcc_state": np.ones(len(t)), "acc_active": np.ones(len(t), bool)}
        found = dt.lane_path_mismatch(signals(assist=assist), dt.Logs(drive=drive, follow=follow))
        self.assertEqual(len(found), 1)
        self.assertAlmostEqual(found[0]["t0"], dclock("02:57:58.295"), delta=0.11)
        self.assertIn("path 78 revision 17", found[0]["evidence"])
        self.assertIn("path 1 revision 1", found[0]["evidence"])
        top = dg.infer(context(reason="lane_end", end_reason="distance_limit", path_mismatch=found))[0]
        self.assertEqual((top[1], top[2]), ("high", "lane_end_stale"))
        self.assertEqual(dg.infer(context(reason="lane_end", end_reason="distance_limit"))[0][2], "lane_end")
        # A lane change: drive on the side path 96 for 2.6 s (03:11:41.1) before the provider's status names it.
        t = np.arange(dclock("03:11:30.0"), dclock("03:11:49.1"), 0.1)
        pid = np.where(t < dclock("03:11:41.1"), 1, np.where(t < dclock("03:11:43.7"), 96, 97))
        follow = al.parse_follow_log(dest_lines(
            '03:10:57.845 {"revision":5,"path_id":1,"updated":true,"end_reason":"player_blocked","left_path_id":null,"right_path_id":89}\n'
            '03:11:43.525 {"revision":6,"path_id":97,"updated":true,"end_reason":"distance_limit","left_path_id":null,"right_path_id":null}\n'))
        assist = {"t": t, "lane_path_id": pid, "lcc_state": np.ones(len(t)), "acc_active": np.ones(len(t), bool)}
        self.assertEqual(dt.lane_path_mismatch(signals(assist=assist), dt.Logs(follow=follow)), [])


FOLLOW_FLIP = (
    "02:57:45.217 route: C:\\x\\follow-lane.route.json game revision 3, 118 prefabs\n"
    "03:08:51.671 prefab mod_ger_97 456b66b0116c0976 at (-1601.4, 9236.4): exits [1:1:ger2:0.1 2:1:ger2:15.0] route 1, "
    "lane rank 0->0, curves [1], join 0.000 m 0.00 deg\n"
    '03:08:51.685 {"revision":4,"path_id":1,"updated":true,"reset":false,"end_reason":"distance_limit","left_path_id":null,'
    '"right_path_id":22}\n'
    "03:11:43.507 prefab mod_ger_97 456b66b0116c0976 at (-1599.7, 9269.9): exits [2:1:ger2:2.5] through 2, lane rank 0->0, "
    "curves [0], join 0.000 m 0.00 deg\n"
    '03:11:43.525 {"revision":6,"path_id":97,"updated":true,"reset":true,"end_reason":"distance_limit","left_path_id":null,'
    '"right_path_id":null}\n')


class RouteLaneChange(unittest.TestCase):
    def test_reversing_after_the_planners_route_lane_change(self):
        # 03:11:49.134 (bag 20261207-030828-b303b1c8): the planner's "lane change right (route)" from 03:11:32.466, the
        # lane change from 03:11:41.1, the right lane misses the route's exit (prefab 456b66b0116c0976), the driver
        # braked and reversed from 03:11:53.9.
        """경로를 위한 차로 변경 후 후진한 원인 분석"""
        t = dclock("03:11:49.134")
        rev = dt.anomaly("reverse", 3, dclock("03:11:53.9"), dclock("03:12:10.0"), "후진", "16.1 s, 최대 25.5 km/h, 78.5 m")
        miss = dt.anomaly("route_mismatch", 2, dclock("03:11:43.5"), dclock("03:11:52.0"), "차로가 경로 출구에 갈 수 없음(prefab 456b66b0116c0976)", "")
        c = context(t=t, reverse_after=[rev], mismatch=[(miss, 65.0)], lane_change=[(dclock("03:11:41.1"), 1)],
                    route_lane_change=(dclock("03:11:32.466"), "lane change right (route): no lane on that side"))
        top = dg.infer(c)[0]
        self.assertEqual((top[1], top[2]), ("high", "route_lane_change"))
        self.assertIn("456b66b0116c0976", top[0])
        # Without the planner's route lane change it stays the reversing rule.
        self.assertEqual(dg.infer(dict(c, route_lane_change=None))[0][2], "reverse_after")

    def test_route_exit_lost_by_the_lane_change_not_the_provider(self):
        # follow.log: prefab 456b66b0116c0976 left by the route's exit 1 at 03:08:51.671, by exit 2 at 03:11:43.507 on path
        # 97 after the planner's route lane change to the right (decision 03:11:32.466, lane change 03:11:41.148).
        """경로 갱신과 차로 변경 중 어느 쪽에서 출구를 놓쳤는지 구분"""
        follow = al.parse_follow_log(dest_lines(FOLLOW_FLIP))
        drive = al.parse_drive_log(dest_lines(
            "03:11:41.148 Lane change to the right over 55.5654 m (into a lane that leaves this one after the change: the path stays "
            "on the lanes) (shortened to stay on the lanes)\n"))
        planner = al.parse_planner_log(dest_lines("03:11:32.466 Decision: lane change right (route): no lane on that side\n"))
        flips = [a for a in dt.provider(signals(), dt.Logs(drive=drive, follow=follow, planner=planner)) if a["kind"] == "route_flip"]
        self.assertEqual(len(flips), 1)
        self.assertIn("456b66b0116c0976", flips[0]["title"])
        self.assertIn("lane change right (route)", flips[0]["cause"])
        self.assertFalse(flips[0]["cause"].startswith("provider"))
        # Without the lane change line the flip stays the provider's restart inside the prefab.
        alone = [a for a in dt.provider(signals(), dt.Logs(follow=al.parse_follow_log(dest_lines(FOLLOW_FLIP))))
                 if a["kind"] == "route_flip"]
        self.assertTrue(alone[0]["cause"].startswith("provider"))


# planner.log lines of the 2026-12-07 21:35 and 2026-12-08 15:37 drives.
OBSTACLE_LOG = """\
21:35:50.577 Obstacle on the lane: 56.7 m ahead of the front bumper (s=201.2), blocked for 1.0 s within 1.4 m; stop line 53.7 m ahead at 25.2 km/h, needs 0.5 m/s^2
21:36:10.000 Decision: keep the lane
21:37:15.395 Obstacle stop ended: the lane clear for 2.0 s
21:49:59.679 Obstacle on the lane: 30.2 m ahead of the front bumper (s=403.7), blocked for 1.0 s within 0.6 m; stop line 27.2 m ahead at 27.3 km/h, needs 1.1 m/s^2
21:50:30.084 Obstacle stop ended: the front bumper is past the obstacle
"""
SHOWN_ONLY = ("Obstacle on the lane: 2.7 m ahead of the front bumper (s=9.6), blocked for 1.0 s within 2.0 m; stop line -0.3 m ahead "
              "at 22.7 km/h, needs inf m/s^2; shown only (needs inf m/s^2, above 2.5)")


class AuditLink(unittest.TestCase):
    def test_obstacle_lines(self):
        """장애물 감지와 해제 로그 해석"""
        kind, d = al.parse_obstacle_line(SHOWN_ONLY)
        self.assertEqual(kind, "start")
        self.assertEqual((d["obstacle_m"], d["s"], d["line_m"], d["kmh"]), (2.7, 9.6, -0.3, 22.7))
        self.assertEqual(d["needs_mps2"], math.inf)
        self.assertFalse(d["acts"])
        self.assertEqual(d["shown_why"], "needs inf m/s^2, above 2.5")
        self.assertEqual(al.parse_obstacle_line("Obstacle stop ended: the obstacle is not on the new lane"),
                         ("ended", {"why": "the obstacle is not on the new lane"}))
        self.assertIsNone(al.parse_obstacle_line("Decision: keep the lane"))

    def test_obstacle_episodes_from_the_log(self):
        """반복 관측을 같은 장애물 사건으로 묶기"""
        log = al.parse_planner_log(lines(OBSTACLE_LOG))
        self.assertEqual(len(log["decisions"]), 1)
        eps = al.obstacle_episodes(log["obstacles"], T0 + 10_000)
        self.assertEqual(len(eps), 2)
        # A start line without "stopping"/"shown only" acted (the planner before the low-speed zones).
        self.assertTrue(eps[0]["acts"])
        self.assertEqual(eps[0]["acts_at"], eps[0]["start"])
        self.assertAlmostEqual(eps[0]["end"] - eps[0]["start"], 84.818, places=3)
        self.assertEqual(eps[1]["ended"], "the front bumper is past the obstacle")
        self.assertEqual((eps[1]["obstacle_m"], eps[1]["needs_mps2"]), (30.2, 1.1))

    def test_damage_steps_skip_missing_samples(self):
        # wear_cabin at 21:37:17.1 and 21:41:44.9 of the 21:35 drive; NaN where a status had no wear.
        """손상도 변화를 계산할 때 결측 구간 제외"""
        t = [0.0, 0.1, 0.2, 0.3, 0.4]
        v = [0.03121948, 0.03124236, math.nan, 0.03124236, 0.03185679]
        steps = al.damage_steps(t, v)
        self.assertEqual([s[0] for s in steps], [0.1, 0.4])
        self.assertAlmostEqual(steps[0][1], 2.288e-5, places=8)
        self.assertAlmostEqual(steps[1][1], 6.1443e-4, places=8)
        self.assertEqual(al.damage_steps([0, 1], [math.nan, 0.09]), [])

    def test_group_times(self):
        """서로 가까운 사건을 시각에 따라 묶기"""
        g = al.group_times([(3.0, "a"), (0.0, "b"), (1.4, "c"), (5.0, "d")], 1.5)
        self.assertEqual([[x[1] for x in grp] for grp in g], [["b", "c"], ["a"], ["d"]])

    def test_route_file_row(self):
        """경로 파일의 버전과 속성 추출"""
        content = {"revision": 6, "start": [10.0, 20.0], "goal": [500.0, -40.0], "polyline": [[10, 20, 0], [110, 20, 1], [110, -40, 2]]}
        msg = {"exists": True, "version": 3, "content": json.dumps(content)}
        row, line = al.route_file_row(msg)
        self.assertEqual((row["revision"], row["unavailable"], row["goal_x"], row["goal_y"], row["points"]), (6.0, "", 500.0, -40.0, 3.0))
        self.assertEqual(line[1], (110.0, 20.0))
        row, line = al.route_file_row({"content": {"revision": 7, "unavailable": "no route"}})
        self.assertEqual((row["unavailable"], line), ("no route", []))
        self.assertIsNone(al.route_file_row({"exists": False, "content": ""}))

    def test_grid_cells_rotated_origin(self):
        """회전된 격자 원점에서 장애물 셀의 세계 좌표 계산"""
        q = math.sin(math.pi / 4)
        info = type("I", (), {"width": 2, "resolution": 0.5, "origin": type("P", (), {
            "position": type("V", (), {"x": 10.0, "y": 20.0})(), "orientation": type("Q", (), {"x": 0.0, "y": 0.0, "z": q, "w": q})()})()})()
        grid = type("G", (), {"info": info, "data": [0, 100, 0, 60]})()
        xs, ys = al.grid_cells(grid, al.GRID_UNEXPLAINED)
        # Cell (column 1, row 0): local (0.75, 0.25), turned 90 degrees: (-0.25, 0.75).
        self.assertAlmostEqual(xs[0], 9.75)
        self.assertAlmostEqual(ys[0], 20.75)
        self.assertEqual(len(xs), 1)

    def test_box_clearance_and_polyline_distance(self):
        """차체 여유 거리와 경로까지 최단거리 비교"""
        boxes = [("tractor", al.box_corners(0.0, 0.0, 0.0, 4.0, 2.0)[0])]
        self.assertEqual(al.box_clearance(0.0, 0.0, boxes), (0.0, "tractor"))
        self.assertAlmostEqual(al.box_clearance(3.0, 0.0, boxes)[0], 1.0)
        self.assertAlmostEqual(al.box_clearance(3.0, 2.0, boxes)[0], math.hypot(1.0, 1.0))
        self.assertEqual(al.box_clearance(0.0, 0.0, []), (math.inf, None))
        line = [(0.0, 0.0), (10.0, 0.0)]
        self.assertAlmostEqual(al.polyline_distance(line, 5.0, 3.0), 3.0)
        self.assertAlmostEqual(al.polyline_distance(line, 13.0, 4.0), 5.0)

    def route_signals(self, truck_y, goal2=(1000.0, 0.0)):
        """Two revisions of a straight route along x (0..1000 m); the second at t=50 s; the truck at x=10 t, y=truck_y(t)."""
        t = T0 + np.arange(0, 60, 0.5)
        pose = {"t": t, "x": 10 * (t - T0), "y": np.array([truck_y(s - T0) for s in t]), "yaw": np.zeros(len(t))}
        route = {"t": np.array([T0, T0 + 50]), "revision": np.array([1.0, 2.0]), "unavailable": np.array(["", ""]),
                 "goal_x": np.array([1000.0, goal2[0]]), "goal_y": np.array([0.0, goal2[1]])}
        line = {"t": route["t"], "off": np.array([0, 2, 4]), "x": np.array([0.0, 1000.0, 0.0, 1000.0]), "y": np.zeros(4)}
        return signals(pose=pose, route=route, route_line=line)

    def test_route_revision_verdicts(self):
        """경로 변경 전후의 추종 이상 판정"""
        import audit_link as lk
        on = lk.route_changes(self.route_signals(lambda s: 8.0))
        self.assertEqual([c["verdict"] for c in on], ["on_route"])
        self.assertAlmostEqual(on[0]["distance_m"], 8.0)
        # Within 5 m until 30 s, then 100 m to the side: the last time within route_on_m (30 m) is 30 s.
        off = lk.route_changes(self.route_signals(lambda s: 5.0 if s <= 30 else 100.0))
        self.assertEqual(off[0]["verdict"], "departure")
        self.assertAlmostEqual(off[0]["left_t"] - T0, 30.0)
        moved = lk.route_changes(self.route_signals(lambda s: 100.0, goal2=(1000.0, 400.0)))
        self.assertEqual(moved[0]["verdict"], "destination")
        never = lk.route_changes(self.route_signals(lambda s: 100.0))
        self.assertEqual(never[0]["verdict"], "not_joined")
        closer = lk.route_changes(self.route_signals(lambda s: 200.0 - 2 * s))
        self.assertEqual(closer[0]["verdict"], "approaching")
        # 13:04 of 2026-12-08: revision 1 "no route" at 13:04:37.7, revision 2 with 285 points at 13:04:53.8, 67 m away.
        sig = self.route_signals(lambda s: 67.0)
        sig.d["route/unavailable"] = np.array(["no route", ""])
        sig.d["route_line/off"] = np.array([0, 0, 2])
        sig.d["route_line/x"], sig.d["route_line/y"] = np.array([0.0, 1000.0]), np.zeros(2)
        self.assertEqual([c["verdict"] for c in lk.route_changes(sig)], ["new_route"])
        an = [dt.anomaly("route_recalc", 3, T0 + 50.2, T0 + 50.2, "r", "prefab 0 → 104", "", "medium")]
        an[0]["revision"] = 2
        lk.route_revisions(an, sig)
        self.assertEqual((an[0]["route_verdict"], an[0]["severity"]), ("new_route", 5))

    def test_takeover_after_the_truck_passed_beside_the_obstacle(self):
        """장애물을 옆으로 지나친 후의 운전 개입 구분"""
        import audit_link as lk
        # The truck along +x at 10 m/s from x=0 on a lane from x=-10; the stop's line at T0 says 30 m ahead of the front
        # bumper (4.658 m ahead of the pose): the place x=34.658 on the lane; one unexplained cell 2.0 m beside it. The
        # tractor's half width 1.25 m and the trailer's 1.275 m leave 0.725 m: the body never covers it (beside). The
        # pose is 2 m past the cell from x > 36.658: the sample at 3.7 s. The stop ended at 1.0 s.
        t = T0 + np.arange(0, 20, 0.1)
        pose = {"t": t, "x": 10 * (t - T0), "y": np.zeros(len(t)), "yaw": np.zeros(len(t))}
        lane = {"t": np.array([T0]), "off": np.array([0, 2]), "x": np.array([-10.0, 500.0]), "y": np.zeros(2)}
        cells = {"t": np.array([T0 + 0.1]), "off": np.array([0, 1]), "x": np.array([34.658]), "y": np.array([2.0])}
        sig = signals(pose=pose, lane=lane, obstacle_cells=cells)
        logs = dt.Logs(planner=al.parse_planner_log(lines(
            "11:08:19.000 Obstacle on the lane: 30.0 m ahead of the front bumper (s=44.7), blocked for 1.0 s within 1.0 m; "
            "stop line 27.0 m ahead at 36.0 km/h, needs 2.4 m/s^2\n11:08:20.000 Obstacle stop ended: the lane clear for 2.0 s\n")))
        sessions = [{"start": T0 - 60, "end": T0 + 6.0, "reason": "driver_brake"}, {"start": T0 + 6.5, "end": T0 + 7.0, "reason": "driver_brake"}]
        found, eps = lk.obstacle_stops([], sig, logs, sessions)
        self.assertEqual(found[0]["ob"]["verdict"], "beside")
        self.assertIsNone(eps[0]["through"])
        self.assertAlmostEqual(eps[0]["passed"] - T0, 3.7, places=6)
        self.assertAlmostEqual(eps[0]["link_until"] - T0, 6.7, places=6)
        # 5 s after the stop's end but 2.3 s after the truck passed: linked; 3.3 s after: not.
        self.assertEqual([s["end"] - T0 for s in eps[0]["takeovers"]], [6.0])
        self.assertIs(lk.obstacle_at(found, T0 + 6.0), found[0])
        self.assertIsNone(lk.obstacle_at(found, T0 + 7.0))

    def test_hitch_angle_at_a_hit(self):
        """충돌 시점 전후 최대 굴절각 집계"""
        import audit_link as lk
        t = T0 + np.arange(0, 4, 0.1)
        # Tractor 0.5 rad, trailer 98 deg less from 2 s: +98 (the 14:01:23.6 yard scrape of 2026-12-08 13:28).
        tyaw = np.where(t - T0 < 2.0, 0.5, 0.5 - math.radians(98.0))
        sig = signals(pose={"t": t, "x": np.zeros(len(t)), "y": np.zeros(len(t)), "yaw": np.full(len(t), 0.5)}, trailer={"t": t, "yaw": tyaw})
        self.assertAlmostEqual(lk.hitch_max(sig, T0, T0 + 3.0), 98.0, places=6)
        self.assertAlmostEqual(lk.hitch_max(sig, T0, T0 + 1.5), 0.0, places=6)
        # Across +-pi: 3.0 - (-2.0) = 5.0 rad wraps to 5.0 - 2 pi = -1.2832 rad = -73.52 deg.
        sig = signals(pose={"t": t, "yaw": np.full(len(t), 3.0)}, trailer={"t": t, "yaw": np.full(len(t), -2.0)})
        self.assertAlmostEqual(lk.hitch_max(sig, T0, T0 + 1.0), math.degrees(5.0 - 2 * math.pi), places=6)

    def test_stop_line_emergency_is_no_lead_vehicle(self):
        # 21:43:49.9 of the 21:35 drive: "Speed set by emergency (stop_line)" at 21:43:40.6 for the obstacle's stop point,
        # lead_id 0; the driver braked 9.3 s later. No "lead" reason from it.
        """정지선 제동을 앞차 긴급 제동으로 오인하지 않음"""
        logs = dt.Logs(drive=al.parse_drive_log(lines(
            "11:08:09.711 Stop point: s=71.36 on path 77 (obstacle on the lane)\n"
            "11:08:09.747 Speed set by emergency (stop_line) (was set)\n")))
        em = dt.anomaly("acc_emergency", 2, T0 - 9.3, T0 - 6.7, "ACC 비상 모드", "2.6 s, 간격 2.5 m", "", "medium")
        gap = dt.anomaly("lead_gap", 2, T0 - 5, T0 - 4, "앞차 가까움", "TTC 1.5 s", "", "medium")
        assist = {"t": np.array([T0 - 9.2]), "lead_id": np.array([0.0]), "lead_gap_m": np.array([15.7]), "accel_target_mps2": np.array([-6.0])}
        dt.explain_emergencies([em], signals(assist=assist), logs)
        lead, stop_line = dg.lead_findings([em, gap])
        self.assertEqual((lead, stop_line), ([gap], [em]))
        c = context(stop_line_emergency=[em])
        self.assertEqual([r[2] for r in dg.infer(c)], ["late_stop"])

    def test_hard_stop_without_game_damage_is_braking(self):
        """손상 증가가 없는 급정차를 제동으로 분류"""
        import audit_link as lk
        t = T0 + np.arange(0, 20, 0.1)
        wear = np.full(len(t), 0.0312)
        hit = wear.copy()
        hit[105:] += 6e-4   # a rise 0.5 s after the stop at 10 s
        for w, kind, sev in ((wear, "emergency_brake", 3), (hit, "collision", 1)):
            sig = signals(status={"t": t, "wear_chassis": w, "wear_cabin": np.full(len(t), 0.02)},
                          vehicle={"t": t, "speed": np.full(len(t), 10.0)})
            an = [dt.anomaly("collision", 1, T0 + 10, T0 + 10.2, "c", "감속 10.6 m/s², 운전자 주행")]
            an += lk.damage(sig)
            lk.separate_collisions(an, sig)
            self.assertEqual((an[0]["kind"], an[0]["severity"]), (kind, sev))
            self.assertEqual(len([a for a in an if a["kind"] == "damage"]), 0 if w is wear else 1)
        # Without the wear in the recording a hard stop stays a suspected collision.
        sig = signals(vehicle={"t": t, "speed": np.full(len(t), 10.0)})
        an = [dt.anomaly("collision", 1, T0 + 10, T0 + 10.2, "c", "e")]
        lk.separate_collisions(an, sig)
        self.assertEqual(an[0]["kind"], "collision")


def square(x0, x1, y0, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=float)


class MapObjects(unittest.TestCase):
    """Damage against map object footprints (research/map_objects): hand-built shapes whose nearest object and
    gap follow from the construction."""
    box = al.box_corners(0.0, 0.0, 0.0, 4.0, 2.0)[0]   # x -2..2, y -1..1, front +x

    def test_footprint_gap(self):
        """차체 외곽 사이의 최근접 거리 산출"""
        g, pb, pf = al.footprint_gap(self.box, square(3.0, 4.0, -0.5, 0.5))
        self.assertAlmostEqual(g, 1.0)
        self.assertAlmostEqual(pb[0], 2.0)
        self.assertAlmostEqual(pf[0], 3.0)
        self.assertEqual(al.footprint_gap(self.box, square(1.5, 3.0, 0.5, 3.0))[0], 0.0)    # a box corner inside
        self.assertEqual(al.footprint_gap(self.box, square(-0.5, 0.5, -0.5, 0.5))[0], 0.0)  # inside the box
        self.assertEqual(al.footprint_gap(self.box, square(-0.2, 0.2, -5.0, 5.0))[0], 0.0)  # crossing edges only
        # The box in the hole of a ring 3 m wide: the gap is to the hole's edge, 1.5 m from the box's left side.
        g = al.footprint_gap(self.box, square(-10, 10, -10, 10), [square(-5, 5, -2.0, 2.5)])[0]
        self.assertAlmostEqual(g, 1.0)

    def test_box_place(self):
        """차량 좌표계에서 충돌 위치 구분"""
        self.assertEqual(al.box_place(self.box, (2.0, 1.0)), ("front_left", 0.0))
        self.assertEqual(al.box_place(self.box, (0.0, -1.0)), ("right", 2.0))
        self.assertEqual(al.box_place(self.box, (-2.0, 0.0)), ("rear", 4.0))
        self.assertEqual(al.box_place(self.box, (-1.6, -0.8))[0], "rear_right")

    def objects(self, pole=True):
        """A pole 0.1 m ahead of the tractor's front right corner (truck_boxes: front 4.658 m, half width 1.25 m) and
        a wall 2.0 m to its left."""
        objs = [{"kind": "wall", "source": "curve_item", "uid": "w", "name": "wall", "collision": True, "floor_z": 50.0,
                 "height_m": [0.0, 3.0], "outer": square(-2.0, 4.0, 3.25, 3.5), "holes": []}]
        if pole:
            objs.append({"kind": "pole", "source": "sign_item", "uid": "p", "name": "lamp", "collision": True, "floor_z": 50.0,
                         "height_m": [0.1, 3.9], "outer": square(al.RIG_FRONT_M + 0.1, al.RIG_FRONT_M + 0.3, -1.6, -1.0), "holes": []})
        for o in objs:
            o["lo"], o["hi"] = o["outer"].min(axis=0), o["outer"].max(axis=0)
        return objs

    def hit(self, **extra):
        import audit_link as lk
        t = T0 + np.arange(0, 10, 0.1)
        sig = signals(pose={"t": t, "x": np.zeros(len(t)), "y": np.zeros(len(t)), "z": np.full(len(t), 50.3), "yaw": np.zeros(len(t))})
        h = dt.anomaly("damage", 1, T0 + 5.0, T0 + 5.0, "d", "e", "부딪힘(벽·연석·표지 등 지도 물체로 봄)", "high")
        h.update(extra)
        return lk, sig, h

    def test_nearest_object_named(self):
        """손상 증가 시점에 가장 가까운 물체 식별"""
        lk, sig, h = self.hit()
        lk.map_object_causes([h], sig, self.objects())
        m = h["map_object"]
        self.assertEqual((m["kind"], m["box"], m["place"], m["confidence"]), ("pole", "tractor", "front_right", "high"))
        self.assertAlmostEqual(m["gap_m"], 0.1, places=6)
        self.assertAlmostEqual(m["gap_at_rise_m"], 0.1, places=6)

    def test_ground_under_the_rig_left_out(self):
        # A raised area under the whole tractor overlaps it (gap 0) but holds its centre: the pole is still named.
        """차체 밑 지면을 충돌 물체에서 제외"""
        lk, sig, h = self.hit()
        under = {"kind": "curb", "source": "prefab_model", "uid": "u", "name": "raised yard", "collision": True, "floor_z": 50.0,
                 "height_m": [0.1, 0.2], "outer": square(-5.0, 4.0, -3.0, 3.0), "holes": []}
        under["lo"], under["hi"] = under["outer"].min(axis=0), under["outer"].max(axis=0)
        lk.map_object_causes([h], sig, self.objects() + [under])
        self.assertEqual(h["map_object"]["kind"], "pole")

    def test_only_a_far_wall(self):
        """차량과 떨어진 벽의 여유 거리 계산"""
        lk, sig, h = self.hit()
        lk.map_object_causes([h], sig, self.objects(pole=False))
        m = h["map_object"]
        self.assertEqual((m["kind"], m["place"], m["confidence"]), ("wall", "left", "low"))
        self.assertAlmostEqual(m["gap_m"], 2.0, places=6)

    def test_other_damaged_body(self):
        # Tractor and trailer both damaged; a kerb 0.2 m right of the trailer (box y -1.275, x -12.624..1.075 with the
        # trailer straight behind) besides the pole 0.1 m from the tractor.
        """다른 차체에서 발생한 손상의 접촉 대상 식별"""
        lk, sig, h = self.hit(damage={"parts": {"tractor": 1e-4, "trailer": 5e-4}})
        t = sig.t("pose")
        sig = signals(pose={k: sig.f("pose", k) for k in ("t", "x", "y", "z", "yaw")}, trailer={"t": t, "yaw": np.zeros(len(t))})
        objs = self.objects()
        kerb = {"kind": "curb", "source": "prefab_model", "uid": "k", "name": "kerb", "collision": True, "floor_z": 50.0,
                "height_m": [0.1, 0.3], "outer": square(-10.0, -8.0, -2.0, -1.475), "holes": []}
        kerb["lo"], kerb["hi"] = kerb["outer"].min(axis=0), kerb["outer"].max(axis=0)
        lk.map_object_causes([h], sig, objs + [kerb])
        self.assertEqual((h["map_object"]["kind"], h["map_object"]["box"]), ("pole", "tractor"))
        m = h["map_object_other"]
        self.assertEqual((m["kind"], m["box"], m["place"]), ("curb", "trailer", "right"))
        self.assertAlmostEqual(m["gap_m"], 0.2, places=6)

    def test_traffic_cause_kept(self):
        """교통 차량 충돌 원인을 지도 물체로 덮어쓰지 않음"""
        lk, sig, h = self.hit(traffic_or_barrier=True)
        cause = h["cause"]
        lk.map_object_causes([h], sig, self.objects())
        self.assertEqual(h["cause"], cause)
        self.assertNotIn("map_object", h)

    def test_other_level_left_out(self):
        """높이가 다른 도로의 물체 제외"""
        lk, sig, h = self.hit()
        objs = self.objects()
        for o in objs:
            o["floor_z"] = 60.0   # a bridge deck 10 m above the truck
        lk.map_object_causes([h], sig, objs)
        self.assertNotIn("map_object", h)


class Report(unittest.TestCase):
    def test_manual_inputs_are_timed_separately_from_disengagements(self):
        """운전자 입력 시각과 자동 제어 해제 시각을 별도로 집계"""
        t = T0 + np.array([0, .1, .2, .3, .4, 1.2, 1.3, 1.4, 1.5])
        sig = dt.Signals({"drive/t": t, "drive/armed": np.ones(len(t), bool), "drive/axes": np.array([7, 7, 7, 7, 7, 7, 7, 2, 7]),
                          "drive/throttle_manual": np.array([0, 1, .5, 0, .8, .7, 0, 0, 1]),
                          "drive/steering_manual": np.array([0, -.5, 0, 0, 0, 0, 0, 1, 1])})
        sessions = [{"start": T0, "end": T0 + 1.5, "reason": "driver_brake"},
                    {"start": T0 + 1.5, "end": T0 + 2, "reason": "yard_done", "yard": True}]
        st = rp.stats(sig, dt.Logs(), sessions)
        self.assertEqual(st["interventions"], 1)
        inputs = st["manual_overrides"]
        self.assertEqual(inputs["throttle"], [{"start_s": t[1], "end_s": t[3]}, {"start_s": t[4], "end_s": t[4]},
                                             {"start_s": t[5], "end_s": t[6]}])
        self.assertEqual(inputs["steering"], [{"start_s": t[1], "end_s": t[2]}])
        self.assertIsNone(inputs["brake"])
        sig.d["drive/brake_manual"] = np.zeros(len(t))
        self.assertEqual(rp.stats(sig, dt.Logs(), sessions)["manual_overrides"]["brake"], [])

    def test_without_logs_road_assist_excludes_yard(self):
        """로그 없이 주행 보조 구간을 찾을 때 야드 제외"""
        t = T0 + np.array([0, .1, .2, .3])
        sig = dt.Signals({"drive/t": t, "drive/armed": np.ones(len(t), bool), "drive/axes": np.full(len(t), 7),
                          "drive/throttle_manual": np.array([1, 1, 0, 1]),
                          "assist/t": t, "assist/acc_active": np.array([0, 1, 1, 0])})
        sessions = [{"start": T0, "end": None, "source": "DriveState"}]
        inputs = rp.stats(sig, dt.Logs(), sessions)["manual_overrides"]
        self.assertEqual(inputs["throttle"], [{"start_s": t[1], "end_s": t[2]}])

    def test_rank_and_csv(self):
        """진단 결과 우선순위와 CSV 출력 행 대조"""
        a = dt.anomaly("topic_gap", 4, T0, T0 + 1, "t", "e", score=9)
        b = dt.anomaly("collision", 1, T0 + 5, T0 + 6, "c", "e", score=1)
        c = dt.anomaly("overspeed", 2, T0 + 2, T0 + 3, "o", "e", score=3)
        d = dt.anomaly("overspeed", 2, T0 + 1, T0 + 2, "o2", "e", score=5)
        ranked = rp.rank([a, b, c, d])
        self.assertEqual([x["title"] for x in ranked], ["c", "o2", "o", "t"])
        text = rp.csv_text(ranked, T0)
        head = text.splitlines()[0].split(",")
        self.assertEqual(head[:4], ["rank", "severity", "severity_name", "kind"])
        self.assertEqual(len(text.splitlines()), 5)


if __name__ == "__main__":
    unittest.main()
