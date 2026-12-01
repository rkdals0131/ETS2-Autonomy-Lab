"""The drive audit's pure parts (apps/audit) without a bag, mcap, matplotlib, ROS or the game: log
parsers, the provider walk attribution, geometry, signal runs, detectors on synthetic signals, the
disengagement reason rules, the ranking and the CSV.

Run: py -3 -m unittest tests.python.test_audit_lib -v   (or pixi run test-python)
"""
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
        self.assertEqual(al.clock_text(T0), "11:08:19.0")
        self.assertAlmostEqual(al.log_time(("11", "10", "30.758"), T0), T0 + 131.758, places=3)
        # A log line just after midnight belongs to the next day.
        late = 1796137140.0  # 23:59:00 KST
        self.assertAlmostEqual(al.log_time(("00", "00", "30"), late) - late, 90.0, places=3)

    def test_parse_log_joins_continuation_lines(self):
        entries = lines("11:08:04.925 Waiting\n  more of it\n11:08:05.633 Next\n")
        self.assertEqual(len(entries), 2)
        self.assertEqual(entries[0][1], "Waiting more of it")

    def test_parse_drive_log(self):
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
        self.assertEqual(al.site_text(f["sites"][1]), "회사 eolo_lines marseille")
        self.assertIs(al.site_at(f["sites"], f["ends"][0]["t"]), f["sites"][0])
        self.assertIsNone(al.site_at(f["sites"], f["ends"][0]["t"] + 1))
        self.assertEqual([r["goal_m"] for r in f["route_ends"]], [2.3, 2.2])
        self.assertEqual(f["other"], [])

    def test_find_logs_folder(self):
        names = ["20261201-110751", "20261201-023018", "bash.exe.stackdump", "20261201-110900"]
        self.assertEqual(al.find_logs_folder(names, "20261201-110804-0631f3b5"), "20261201-110751")
        self.assertIsNone(al.find_logs_folder(["20261201-100000"], "20261201-110804-0631f3b5"))


class ProviderWalks(unittest.TestCase):
    def prefab(self, t, x, rank=0):
        return {"t": t, "x": x, "y": 0.0, "rank_in": rank, "rank_out": rank}

    def test_main_walk_is_the_first_of_a_cycle_that_wrote(self):
        truck = lambda t: (0.0, 0.0)  # noqa: E731
        ps = [self.prefab(10.00, 100), self.prefab(10.01, 400), self.prefab(10.02, 30, 1), self.prefab(10.03, 250, 1),
              self.prefab(20.00, 60)]
        statuses = [(10.1, {"updated": True}), (25.0, {"updated": True})]
        al.assign_walks(ps, statuses, truck)
        self.assertEqual([p["main"] for p in ps], [True, True, False, False, False])
        self.assertEqual(ps[2]["walk"], ps[3]["walk"])
        self.assertNotEqual(ps[1]["walk"], ps[2]["walk"])

    def test_end_path_needs_the_same_end_reason(self):
        statuses = [(5.01, {"updated": True, "end_reason": "distance_limit", "path_id": 30}),
                    (9.01, {"updated": True, "end_reason": "loop", "path_id": 32})]
        self.assertIsNone(al.end_path(5.0, "loop", statuses))
        self.assertEqual(al.end_path(9.0, "loop", statuses), 32)


class Decisions(unittest.TestCase):
    def test_decision_parts(self):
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
        t = np.arange(10) * 0.1
        mask = np.array([0, 1, 1, 0, 1, 1, 1, 0, 0, 1], dtype=bool)
        self.assertEqual(al.runs(mask, t), [(1, 2), (4, 6), (9, 9)])
        self.assertEqual(al.runs(mask, t, min_s=0.15), [(4, 6)])
        self.assertEqual(al.runs(mask, t, join_s=0.2), [(1, 6), (9, 9)])

    def test_value_runs_and_flapping(self):
        t = [0, 0.1, 0.2, 0.3, 1.0, 1.1, 5.0]
        v = ["stop", "stop", "", "", "stop", "", "stop"]
        eps = al.value_runs(v, t)
        self.assertEqual([(e["start"], e["end"]) for e in eps], [(0, 0.1), (1.0, 1.0), (5.0, 5.0)])
        flagged = al.flapping(eps, short_s=2.0, again_s=3.0)
        self.assertEqual(len(flagged), 2)  # the first comes back within 3 s; the second came back within 3 s

    def test_last_at(self):
        times = np.array([0.0, 1.0, 2.0])
        vals = np.array([10.0, 11.0, 12.0])
        self.assertEqual(al.last_at(times, vals, 1.5), 11.0)
        self.assertTrue(math.isnan(al.last_at(times, vals, 5.0, stale_s=1.0)))
        out = al.last_at_many(times, vals, [-1.0, 0.5, 2.2], stale_s=0.5)
        self.assertTrue(math.isnan(out[0]))
        self.assertEqual(out[2], 12.0)

    def test_motion_accel_uses_speed_magnitude(self):
        sim = np.arange(0, 2, 1 / 60)
        v = 5.0 - 2.0 * sim
        a = al.motion_accel(sim, v)
        self.assertAlmostEqual(float(np.nanmedian(a)), -2.0, places=3)
        # Speeding up backwards is speeding up.
        a = al.motion_accel(sim, -1.0 - 1.5 * sim)
        self.assertAlmostEqual(float(np.nanmedian(a)), 1.5, places=3)

    def test_path_length_skips_jumps(self):
        d = al.path_length([0, 3, 6, 1006], [0, 4, 8, 8])
        self.assertEqual(list(d), [0.0, 5.0, 10.0, 10.0])


class Geometry(unittest.TestCase):
    def test_box_gap(self):
        one = al.box_corners(0, 0, 0, 4, 2)[0]
        others = al.box_corners([5, 0, 1, 0], [0, 3, 0.5, 0], [0, 0, 0.3, math.pi / 4], [4, 4, 4, 1], [2, 2, 2, 1])
        g = al.box_gap(one, others)
        self.assertAlmostEqual(g[0], 1.0, places=6)    # 1 m apart along x
        self.assertAlmostEqual(g[1], 1.0, places=6)    # 1 m apart along y
        self.assertEqual(g[2], 0.0)                    # overlapping
        self.assertEqual(g[3], 0.0)                    # inside

    def test_truck_boxes(self):
        boxes = dict(al.truck_boxes(0, 0, 0, 5.3, -2.5, trailer_yaw=0.0))
        self.assertAlmostEqual(boxes["tractor"][:, 0].max(), 5.3)
        self.assertAlmostEqual(boxes["tractor"][:, 0].min(), -2.5)
        # Trailer: front 1.6 m ahead of the kingpin (0.5 m ahead of the pose), 13.6 m long.
        self.assertAlmostEqual(boxes["trailer"][:, 0].max(), 2.1)
        self.assertAlmostEqual(boxes["trailer"][:, 0].min(), 2.1 - 13.6)

    def test_polyline(self):
        line = al.Polyline([[0, 0], [10, 0], [10, 10]])
        s, lat, inside = line.project(5, 1)
        self.assertEqual((s, lat, inside), (5.0, 1.0, True))
        s, lat, inside = line.project(-3, 0)
        self.assertFalse(inside)
        self.assertAlmostEqual(line.heading_at(15), math.pi / 2)
        self.assertEqual(line.length, 20.0)

    def test_heading_change_and_turn_side(self):
        a = np.linspace(0, math.pi / 2, 50)
        x, y = 20 * np.sin(a), 20 * (1 - np.cos(a))
        dist = al.path_length(x, y)
        dh = al.heading_change(x, y, a, dist, 0.0, dist[-1])
        self.assertAlmostEqual(dh, 90.0, delta=1.0)
        self.assertTrue(al.turn_side_ok(-1, dh))
        self.assertFalse(al.turn_side_ok(1, dh))
        self.assertIsNone(al.turn_side_ok(1, 5.0))

    def test_revisits_find_a_second_lap(self):
        a = np.linspace(0, 4 * math.pi, 400)
        t = np.arange(400) * 0.5
        x, y = 30 * np.cos(a), 30 * np.sin(a)
        hits = al.revisits(t, x, y, a + math.pi / 2)
        self.assertTrue(hits)
        self.assertGreater(t[hits[0][0]] - t[hits[0][1]], 30)
        line = np.linspace(0, 1000, 200)
        self.assertEqual(al.revisits(np.arange(200.0), line, line * 0, np.zeros(200)), [])

    def test_needed_decel(self):
        self.assertAlmostEqual(al.needed_decel(10, 27), 2.0)
        self.assertEqual(al.needed_decel(10, 1.5), math.inf)
        self.assertEqual(al.needed_decel(0, 10), 0.0)


class Replay(unittest.TestCase):
    def test_replay_arrays(self):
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
        v = np.concatenate([np.full(120, 3.3), np.linspace(3.3, 0, 20), np.zeros(120)])
        veh = self.vehicle(v)
        n = len(v)
        found = dt.collisions(signals(vehicle=veh, actuation={"t": veh["t"], "brake_applied": np.zeros(n), "throttle_applied": np.zeros(n)}))
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0]["severity"], 1)
        self.assertIn("충돌", found[0]["title"])
        braking = np.zeros(n)
        braking[100:150] = 1.0  # the pedal a little before the drop: the applied brake lags
        found = dt.collisions(signals(vehicle=veh, actuation={"t": veh["t"], "brake_applied": braking, "throttle_applied": np.zeros(n)}))
        self.assertEqual(found, [])

    def test_reversing(self):
        v = np.concatenate([np.zeros(60), np.full(120, -2.0), np.zeros(60)])
        veh = self.vehicle(v)
        pose = {"t": veh["t"], "x": np.cumsum(v) / 60, "y": np.zeros(len(v)), "yaw": np.zeros(len(v))}
        found = dt.reversing(signals(vehicle=veh, pose=pose))
        self.assertEqual(len(found), 1)
        self.assertIn("7.2 km/h", found[0]["evidence"])

    def test_lcc_error_and_merge_reference(self):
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
        n = 50
        t = T0 + np.arange(n) * 0.1
        stop = {"t": t, "s": np.r_[np.full(10, np.nan), np.full(40, 120.0)], "reason": np.r_[np.zeros(10), np.ones(40)],
                "prefab_uid": np.full(n, 7, dtype=np.uint64), "number": np.zeros(n), "path_id": np.ones(n)}
        assist = {"t": t, "lane_path_id": np.ones(n), "lane_s_m": np.full(n, 105.0), "truck_front_m": np.full(n, 5.3),
                  "truck_rear_m": np.full(n, -2.5)}
        veh = {"t": t, "speed": np.full(n, 12.0)}
        found = [x for x in dt.stops(signals(stop=stop, assist=assist, vehicle=veh)) if x["kind"] == "late_stop"]
        self.assertEqual(len(found), 1)  # front bumper 120 - (105 + 6.8) = 8.2 m at 12 m/s
        self.assertIn("필요 감속", found[0]["evidence"])

    def test_lane_change_withdrawn_and_cross_check(self):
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
        self.assertEqual(contact["confidence"], "높음")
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
         "lcc_state": 1, "offset_max": 0.1, "offset_signed": 0.1, "speed_before": 30.0, "lat_accel": [], "route_error": ""}
    c.update(over)
    return c


class SiteEnds(unittest.TestCase):
    """P1-16: a lane ending at the route's end, a facility's entry or a ferry is no dead end chosen instead
    of the route; the evidence goes with it."""

    def test_verdicts(self):
        site = {"kind": "company", "name": "eolo_lines marseille"}
        sev, title, cause, conf = dt.site_end_verdict("route_end", site, True, 2.3, [(T0, T0 + 20)], (T0 + 25, 13.0))
        self.assertEqual(sev, 5)
        self.assertIn("경로 끝(route_end)", title)
        self.assertIn("회사 eolo_lines marseille", title)
        self.assertTrue(cause.startswith("목적지: 게임 경로의 끝"))
        for words in ("goal에서 2.3 m", "planner 목적지 정지", "게임 경로가", "13 m 앞"):
            self.assertIn(words, cause)
        self.assertNotIn("막다른", cause)
        self.assertEqual(dt.site_end_verdict("ferry", {"kind": "ferry", "name": "porto_vec"}, True)[0], 5)
        self.assertIn("페리", dt.site_end_verdict("ferry", None, False)[2])
        # A facility's entry with a route: the lane did not end at the route's end (2); without one, the default rule's.
        sev, _, cause, conf = dt.site_end_verdict("site_entry", site, True)
        self.assertEqual((sev, conf), (2, "중간"))
        self.assertIn("벗어났거나", cause)
        self.assertEqual(dt.site_end_verdict("site_entry", site, True, main=False)[0], 3)
        self.assertEqual(dt.site_end_verdict("site_entry", None, False)[0], 5)

    def test_provider_classifies_the_route_end(self):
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
        self.assertIn("목적지", site[0]["cause"])
        self.assertIn("planner 목적지 정지 11:08:39.0", site[0]["cause"])
        self.assertIn("게임 경로가 11:09:00.0에 사라짐", site[0]["cause"])
        self.assertEqual(site[0]["end_reason"], "route_end")
        # A real dead end keeps the provider cause.
        dead = [a for a in found if a["kind"] == "lane_end"]
        self.assertEqual(len(dead), 1)
        self.assertIn("막다른 길", dead[0]["cause"])

    def test_decision_state_only_where_the_drive_state_is_known(self):
        # The planner decides from T0, the relay's DriveState is recorded from T0 + 2.1 (the fifth drive's start).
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
        self.assertEqual(found[0]["title"], "어시스트가 꺼졌는데 판단은 주행 중")


class Reasons(unittest.TestCase):
    def test_pause_and_lane_end(self):
        self.assertEqual(dg.infer(context(reason="game_paused"))[0][2], "pause")
        self.assertEqual(dg.infer(context(reason="lane_end", end_reason="loop"))[0][2], "lane_end")

    def test_lane_end_at_the_route_end_and_the_autopilots_ends(self):
        top = dg.infer(context(reason="lane_end", end_reason="route_end", autopilot=True, detail="stopped at the lane end"))[0]
        self.assertEqual(top[2], "lane_end")
        self.assertIn("목적지(경로 끝)", top[0])
        self.assertIn("주차 브레이크 없이", top[0])
        top = dg.infer(context(reason="lane_end", end_reason="site_entry", autopilot=True,
                               detail="stopped at the lane's end (site_entry): parking brake set"))[0]
        self.assertIn("시설 입구", top[0])
        self.assertNotIn("없이", top[0])
        self.assertEqual(dg.infer(context(reason="destination_arrived", detail="parking brake set"))[0][2], "arrived")
        top = dg.infer(context(reason="autopilot_start_failed", detail="not on a lane (x): drive onto the lane, then engage"))[0]
        self.assertEqual(top[2], "start_failed")
        self.assertIn("not on a lane", top[0])
        self.assertEqual(dg.infer(context(reason="autopilot_no_lane", detail="nobody steered (LCC off): stopped"))[0][2], "no_lane")
        top = dg.infer(context(reason="pad_button_off", lcc_state=3))[0]
        self.assertEqual(top[2], "pad_off")
        self.assertIn("차로 찾는 중", top[0])

    def test_collision_comes_first(self):
        col = dt.anomaly("collision", 1, T0 - 4, T0 - 3.8, "충돌 의심", "감속 15.8 m/s²")
        flip = dt.anomaly("route_flip", 2, T0 - 40, T0 - 39, "같은 prefab에서 경로 출구가 다른 출구로 바뀜(prefab 1)", "")
        late = dt.anomaly("route_off", 2, T0 + 5, T0 + 6, "after", "")
        top = dg.infer(context(collision=[col], route_off=[flip, late], reverse_after=[col]))[0]
        self.assertEqual(top[2], "collision")
        self.assertIn("prefab 1", top[0])
        self.assertNotIn("after", top[0])  # decided after the collision: not why it went there

    def test_diverged_with_route_and_without(self):
        div = {"kind": "turned", "max_m": 60.0, "first": T0 + 2, "heading_deg": 90.0}
        off = dt.anomaly("route_off", 2, T0 - 100, T0 - 2, "차로가 경로를 벗어나는 곳(prefab 9)", "")
        self.assertEqual(dg.infer(context(divergence=div, lane_turn=0.0, turn_after=92.0, route_off=[off]))[0][2], "diverged_route")
        top = dg.infer(context(divergence=div, lane_turn=0.0, turn_after=92.0,
                               route={"revision": 5, "prefabs": 0, "unavailable": "no route"}))[0]
        self.assertEqual(top[2], "diverged")
        self.assertIn("경로 없음", top[0])
        self.assertEqual(top[1], "높음")

    def test_set_speed_change_and_curve_takeover(self):
        top = dg.infer(context(reason="cruise_button_off", set_kmh=37.0, next_start=T0 + 5, next_set_kmh=91.0))[0]
        self.assertEqual(top[2], "set_speed")
        top = dg.infer(context(reason="driver_steering", onsets={"steering": {"start": T0 - 5, "lead_s": 5, "peak": -1.0}},
                               lane_turn=-39.0, turn_after=-43.0, divergence={"kind": "near", "max_m": 1.7, "first": None, "heading_deg": 2},
                               driver_throttle_s=7.0))[0]
        self.assertEqual(top[2], "curve_takeover")
        self.assertEqual(top[1], "중간")

    def test_unknown(self):
        top = dg.infer(context(onsets={"brake": {"start": T0, "lead_s": 0.0, "peak": 1.0}}))[0]
        self.assertEqual(top[2], "unknown")
        self.assertIn("브레이크", top[0])


class Report(unittest.TestCase):
    def test_rank_and_csv(self):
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
