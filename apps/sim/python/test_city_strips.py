"""city_strips.py and city_batch.py on a synthetic strip (no game, no provider): S42.

  py -3 -m unittest -v test_city_strips      (in apps/sim/python)

검증 수준: 구성요소 시험  [city_strips](city_strips.py) [city_batch](city_batch.py)
"""
import json
import tempfile
import unittest
from pathlib import Path

import city_batch
import city_strips


def line(x0, y0, x1, y1, n=20):
    return [[x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, 0.0] for i in range(n + 1)]


def lane(id_, kind, item, rank, pts, nxt=(), prv=(), left=None, right=None, route_item=True, group=1):
    import math
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    return {"id": id_, "kind": kind, "item": item, "rank": rank, "lanes_in_group": group, "on_route": route_item, "route_item": route_item,
            "width_m": 4.5, "class": "local", "speed_mps": 13.9, "length_m": length, "points": pts, "next": list(nxt), "prev": list(prv),
            "left": left, "right": right, "semaphores": []}


def strip():
    """Road a1 (2 lanes, +x, 0-100 m) -> prefab b2 (straight curves 0, 1 to the strip's exit node n1; curve 2
    from the left lane turns left to node n2) -> road d4 (2 lanes, 110-300 m); branch c3 (+y, 190 m)."""
    L = [
        lane("r:a1:0", "road", "a1", 0, line(0, 4.5, 100, 4.5), nxt=["j:b2:1", "j:b2:2"], right="r:a1:1", group=2),
        lane("r:a1:1", "road", "a1", 1, line(0, 0, 100, 0), nxt=["j:b2:0"], left="r:a1:0", group=2),
        lane("j:b2:0", "junction", "b2", 0, line(100, 0, 110, 0, 5), nxt=["r:d4:1"], prv=["r:a1:1"]),
        lane("j:b2:1", "junction", "b2", 1, line(100, 4.5, 110, 4.5, 5), nxt=["r:d4:0"], prv=["r:a1:0"]),
        lane("j:b2:2", "junction", "b2", 2, [[100, 4.5, 0], [103, 5.5, 0], [105, 8, 0], [105, 10, 0]], nxt=["r:c3:0"], prv=["r:a1:0"], route_item=False),
        lane("r:d4:0", "road", "d4", 0, line(110, 4.5, 300, 4.5), prv=["j:b2:1"], right="r:d4:1", group=2),
        lane("r:d4:1", "road", "d4", 1, line(110, 0, 300, 0), prv=["j:b2:0"], left="r:d4:0", group=2),
        lane("r:c3:0", "road", "c3", 0, line(105, 10, 105, 200), prv=["j:b2:2"], route_item=False),
    ]
    graph = {"format": "ets2-lane-graph", "version": 1, "route": {"source": "none", "length_m": 300, "start": [0.0, 2.0], "goal": [300, 0]},
             "lanes": L, "entries": ["r:a1:0", "r:a1:1"], "exits": ["r:d4:0", "r:d4:1", "r:c3:0"]}
    dump = {"prefabs": [{"uid": "b2", "nodes": [
        {"node": 0, "uid": "n0", "input_curves": [0, 1, 2, -1], "output_curves": [-1]},
        {"node": 1, "uid": "n1", "input_curves": [-1], "output_curves": [0, 1, -1]},
        {"node": 2, "uid": "n2", "input_curves": [-1], "output_curves": [2, -1]}]}]}
    return graph, dump


class StripTools(unittest.TestCase):
    def test_event_entries(self):
        """[실게임 대조](sil_replay.py)에서 유지 중인 상태를 중복 집계하지 않고 미계측 주행을 0회로 간주하지 않는다."""
        from sil_replay import event_comparison
        with tempfile.TemporaryDirectory() as tmp:
            logs = Path(tmp)
            (logs/"drive.log").write_text("t wide_turn=left\nt wide_turn=left\nt MPPI does not drive: stale\n")
            (logs/"planner.log").write_text("t Stop in force: barrier\n")
            (logs/"follow.log").write_text('t {"revision":1,"route_events":[]}\n')
            summary = logs/"episodes.jsonl"
            summary.write_text('{"drive_events":{"wide_turn":1,"barrier":1}}\n')
            events = event_comparison(logs, [summary])
            self.assertEqual(events["game"]["wide_turn"], 1)
            self.assertEqual(events["missing_in_sil"], ["stale"])
            old = logs/"old.jsonl"
            old.write_text('{}\n')
            with self.assertRaises(ValueError):
                event_comparison(logs, [old])

    def test_lane_end_before_destination(self):
        """경로 끝에 도달해도 목적지에 도착하지 않으면 완주로 인정하지 않음 [완주 판정](closed_loop.py)"""
        import closed_loop
        self.assertFalse(closed_loop.finished(dict(route_kind="own", end="lane_end")))
        self.assertTrue(closed_loop.finished(dict(route_kind="own", end="arrived")))
        self.assertTrue(closed_loop.finished(dict(route_kind="turn", end="lane_end")))

    def test_toll_verdict(self):
        """실제 통과가 없거나 트럭 불가 부스로 진입한 주행은 실패한다. [집계](driving_quality.py)"""
        import driving_quality as quality
        gate = dict.fromkeys(quality.TOLL_COUNTS, 0)
        self.assertFalse(quality.toll_result(dict(gate, passed_s=-1))["passed"])
        self.assertFalse(quality.toll_result(dict(gate, passed_s=10, wrong_booth=True))["passed"])
        self.assertTrue(quality.toll_result(dict(gate, passed_s=10))["passed"])

    def test_open_road_summary(self):
        """관측 시간이 다른 주행의 거리와 시간을 합치고 철회 원인을 보존한다. [집계](driving_quality.py)"""
        import driving_quality as quality
        rows = []
        for seconds, speed in [(1, 0), (3, 10)]:
            measured = dict(open_s=seconds, slow_s=seconds if not speed else 0, open_m=speed*seconds,
                            target_m=10*seconds, corner_hesitation=int(not speed), launch_times_s=[-1]*4,
                            lane_change_stats=dict(requested=1, withdrawn={"turn signal on for 3 s": 1}))
            rows.append(dict(traffic="empty", policy="teacher", end="arrived",
                             quality=quality.episode({"driving_quality": measured})))
        summary, = quality.aggregate(rows).values()
        self.assertEqual(summary["free_road_efficiency"], 75)
        self.assertEqual(summary["slow_open_ratio"], 25)
        self.assertEqual(summary["corner_hesitation"], 1)
        self.assertEqual(summary["lane_change_stats"]["withdrawn"], {"turn signal on for 3 s": 2})

    def test_fallback_intervals(self):
        """A run ending under fallback has no final recovery. [Diagnostics](driving_quality.py)"""
        import driving_quality
        import numpy as np
        stats = driving_quality.events([True, True, False, True], np.array([.1, .1, .1, .04]), "zero")
        self.assertEqual(stats["zero_segments"], 2)
        self.assertEqual(stats["zero_returns"], 1)
        self.assertAlmostEqual(stats["zero_s"], .24)
        self.assertAlmostEqual(stats["zero_longest_s"], .2)

    def test_exit_entry(self):
        """Losing exit metadata at a split is insufficient evidence of a lane change. [Exit](driving_quality.py)"""
        import driving_quality
        import numpy as np
        data = dict(delta=np.array([1, 1, 0, 0]), remaining=np.array([20., 18., -1., -1.]),
                    travel=np.array([0., 2., 4., 6.]), directed=np.ones(4, bool),
                    available=np.ones(4, bool), selected=np.zeros(4, bool))
        centered = np.array([True, False, False, True])
        self.assertEqual(driving_quality.exits(data, None, np.zeros(4), centered)["entered"], 0)
        entry = driving_quality.exits(data, None, np.array([0, 0, 1, 0]), centered)
        self.assertEqual(entry["entered"], 1)
        self.assertEqual(entry["margin_m"], 14)

    def test_reversals(self):
        """Noise around neutral cannot turn one steering reversal into many. [Controls](driving_quality.py)"""
        import driving_quality
        import numpy as np
        self.assertEqual(driving_quality.reversals(np.array([.2, -.01, .01, -.2]), .1, .5), 2)

    def test_cut_route(self):
        """절단한 도로 구간에서 경로 항목과 연결 유지"""
        items = [{"kind": k, "uid": u, "entry_node": "e", "exit_node": "x", "s_start_m": s, "length_m": 100.0}
                 for k, u, s in [("road", "1", 0), ("prefab", "2", 100), ("road", "3", 200), ("gap", None, 300), ("road", "5", 400)]]
        route = {"source": "game", "length_m": 500.0, "items": items, "polyline": [[100.0 * i, 0.0, 0.0] for i in range(6)],
                 "game_distance_m": 1.0}
        cut = city_strips.cut_route(route, 1, None)
        self.assertEqual([i["uid"] for i in cut["items"]], ["2", "3"])        # the gap ends the cut
        self.assertEqual(cut["items"][0]["s_start_m"], 0)
        self.assertEqual(cut["items"][1]["s_start_m"], 100)
        self.assertAlmostEqual(cut["length_m"], 200.0)
        self.assertEqual(cut["start"], [100.0, 0.0])
        self.assertEqual(cut["goal"], [300.0, 0.0])
        self.assertEqual(cut["cut"]["to_item"], 3)
        self.assertNotIn("game_distance_m", cut)
        self.assertEqual(route["items"][1]["s_start_m"], 100)               # the input is left as it was

    def test_curveless_item_on_second_crossing(self):
        """같은 교차로를 두 번 지나는 경로에서 트럭용 곡선이 없는 통과만 찾음"""
        # 게임의 mod_ger_49 교차로 4cd14de43ea6a7d2: 0번 노드에서 1번 노드로 가는 곡선은 없다.
        a, b, c = "4cd14de8b8a6a8fb", "4cd14de82726a8fc", "4cd14de82d66a8fd"
        items = [dict(uid="4cd14de4a566aa00", entry_node="4cd14de8aae6ac0b", exit_node=b),
                 dict(uid="4cd14de43ea6a7d2", entry_node=b, exit_node=c),
                 dict(uid="4cd14de43ea6a7d2", entry_node=a, exit_node=b)]
        error = f"prefab 4cd14de43ea6a7d2: no curves from node {a} to {b}"
        self.assertEqual(city_strips.curveless_item(items, error), 2)
        self.assertIsNone(city_strips.curveless_item(items[:2], error))

    def test_c1_route_and_turn_offs(self):
        """주 경로와 분기 경로를 분리하고 회전 방향 확인"""
        graph, dump = strip()
        route = city_strips.c1_route(graph, dump)
        self.assertEqual(len(route["items"]), 1)
        it = route["items"][0]
        self.assertEqual((it["uid"], it["entry_node"], it["exit_node"]), ("b2", "n0", "n1"))
        self.assertNotIn("goal", route)
        turns = city_strips.turn_offs(graph, dump, route)
        self.assertEqual(len(turns), 1)
        t = turns[0]
        self.assertEqual((t["exit_node"], t["turn"]), ("n2", "left"))
        self.assertGreater(t["turn_deg"], 30)
        self.assertEqual(t["route"]["items"][-1]["exit_node"], "n2")
        self.assertEqual(route["items"][0]["exit_node"], "n1")               # the strip's own route is unchanged
        # A short branch is skipped.
        self.assertEqual(city_strips.turn_offs(graph, dump, route, min_branch_m=500), [])

    def test_lane_starts(self):
        """차로별 출발 좌표와 방향 계산"""
        graph, _ = strip()
        starts = city_strips.lane_starts(graph, 0.0, 2.0)
        self.assertEqual(len(starts), 2)
        self.assertEqual(starts[0][:2], [10.0, 4.5])                         # rank 0 (left) first
        self.assertEqual(starts[1][:2], [10.0, 0.0])
        self.assertAlmostEqual(starts[0][2], 0.0)

    def test_plan_and_counts(self):
        """실행 계획 조합과 표본 집계 대조"""
        graph, dump = strip()
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            route = city_strips.c1_route(graph, dump)
            turns = city_strips.turn_offs(graph, dump, route)
            s = {"name": "s42-x", "graph": "g.json", "junctions": "j.json", "route": "r.json", "max_lanes": 2,
                 "lane_starts": city_strips.lane_starts(graph, 0, 2),
                 "turn_routes": [{"name": "s42-x-t0n2", "route": "t.json"}] * len(turns)}
            (d / "s42-x.strip.json").write_text(json.dumps(s), encoding="utf-8")
            args = type("A", (), {"maps": str(d), "strips": None, "extra": ["s42-x=--set-speed 90"], "draw_seed": 1, "lanes": "all",
                                  "turns": "all", "seeds": "1-2", "seconds": 600, "auto_share": 1.0, "paired": True})
            runs = city_batch.plan(args)
            # (own + 1 turn) x 2 lanes x 2 seeds x (confirm, auto).
            self.assertEqual(len(runs), 16)
            self.assertEqual([r["seed"] for r in runs[:8]], [1] * 8)          # seed-major
            r = next(r for r in runs if r["turn"] != "own" and r["overtake"] == "auto")
            self.assertIn("--no-goal", r["args"])
            self.assertIn("--start", r["args"])
            self.assertEqual(r["args"][r["args"].index("--overtake") + 1], "auto")
            self.assertEqual(r["args"][r["args"].index("--map-name") + 1], "s42-x")
            self.assertIn("90", r["args"])
            # Lane change rows by the planner's reason.
            rows = [{"decision": "keep lane", "ego": {"lane_change": {"side": 0, "state": "none"}}},
                    {"decision": "lane change left (route): signalling", "ego": {"lane_change": {"side": -1, "state": "signal"}}},
                    {"decision": "lane change right (keep right): moving over", "ego": {"lane_change": {"side": 1, "state": "execute"}}}]
            f = d / "samples.jsonl"
            f.write_text("".join(json.dumps(x, separators=(",", ":"), sort_keys=True) + "\n" for x in rows), encoding="utf-8")
            c = city_batch.count_samples(f)
            self.assertEqual((c["samples"], c["lane_change"], c["reason:route"], c["reason:keep right"]), (3, 2, 1, 1))


if __name__ == "__main__":
    unittest.main()
