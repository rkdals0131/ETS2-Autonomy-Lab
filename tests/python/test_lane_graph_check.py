"""research/lane_graph_check.py on hand-made lane graph files (docs/37): a good miniature strip
passes; broken ones (one-sided links, an id that names no lane, a joint gap without an offset and a
side lane group that does not add up, no route from the start to the end) fail with the problem
named; a route that needs a lane change passes, and fails with --strict.

Run: py -3 -m unittest tests.python.test_lane_graph_check -v   (or pixi run test-python)

검증 수준: 구성요소 시험  [lane_graph_check](../../research/lane_graph_check.py)
"""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "research"))
import lane_graph_check as lgc  # noqa: E402


def line(x0, y0, x1, y1, step=2.0):
    n = max(1, int(round(((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5 / step)))
    return [[round(x0 + (x1 - x0) * i / n, 3), round(y0 + (y1 - y0) * i / n, 3), 10.0] for i in range(n + 1)]


def lane(lid, kind, item, rank, group, points, on_route=True, **extra):
    length = sum(((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2) ** 0.5 for a, b in zip(points, points[1:]))
    d = {"id": lid, "kind": kind, "item": item, "rank": rank, "lanes_in_group": group, "on_route": on_route, "route_item": True,
         "width_m": 4.5, "class": "motorway", "speed_mps": 23.61, "small_vehicles_only": False, "length_m": round(length, 2),
         "points": points, "next": [], "prev": [], "left": None, "right": None, "semaphores": []}
    d.update(extra)
    return d


def good():
    """Road a (two lanes, 40 m east) -> curve of prefab p from its right lane -> road b (one lane).
    The left lane ends at the prefab (a lane drop). A traffic light on the curve."""
    a0 = lane("r:a:f:0", "road", "a", 0, 2, line(0, 2.25, 40, 2.25))
    a1 = lane("r:a:f:1", "road", "a", 1, 2, line(0, -2.25, 40, -2.25))
    a0["right"], a1["left"] = a1["id"], a0["id"]
    j = lane("j:p:3", "junction", "p", 3, 1, line(40, -2.25, 52, -2.25, 1.5),
             semaphores=[{"s": 0, "s_locator": 1.2, "type": "traffic_light", "prefab": "p", "semaphore": 0, "semaphore_type": "TrafficLightMinor",
                          "descriptor_type": "UseProfile", "profile": "cr_1x1"}])
    b0 = lane("r:b:f:0", "road", "b", 0, 1, line(52, -2.25, 90, -2.25))
    a1["next"], j["prev"] = [j["id"]], [a1["id"]]
    j["next"], b0["prev"] = [b0["id"]], [j["id"]]
    return {"format": "ets2-lane-graph", "version": 1, "frame_id": "world", "created": "2026-11-30T00:00:00.000Z", "game_version": "1.62.3.3",
            "route": {"source": "none", "length_m": 90.0, "start": [0, 0], "goal": [90, -2.25]},
            "lanes": [a0, a1, j, b0], "entries": ["r:a:f:0", "r:a:f:1"], "exits": ["r:b:f:0"]}


def by_id(doc, lid):
    return next(l for l in doc["lanes"] if l["id"] == lid)


class LaneGraphCheckTest(unittest.TestCase):
    def run_file(self, doc, *flags):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "graph.json"
            path.write_text(json.dumps(doc), encoding="utf-8")
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                code = lgc.main([str(path), "--json", *flags])
        return code, json.loads(out.getvalue()), err.getvalue()

    def test_good_miniature(self):
        """정상 차로 그래프의 도달 가능성과 옆 차로 관계 확인"""
        code, summary, err = self.run_file(good())
        self.assertEqual(code, 0, err)
        self.assertEqual(summary["lanes"], 4)
        self.assertEqual(summary["route_path_lanes"], 3)
        self.assertTrue(summary["route_path_next_only"])
        self.assertEqual(summary["lane_count_changes"], 1)   # 2 lanes -> 1 lane along the route
        self.assertEqual(summary["semaphores"], 1)
        self.assertEqual(summary["side_branches"], 0)

    def test_one_sided_link(self):
        """한 방향만 기록된 차로 연결 검출"""
        doc = good()
        by_id(doc, "r:b:f:0")["prev"] = []
        by_id(doc, "r:a:f:0")["right"] = None
        code, summary, err = self.run_file(doc)
        self.assertEqual(code, 1)
        self.assertIn("symmetry: 2", err)
        self.assertIn("j:p:3 -> r:b:f:0: r:b:f:0.prev lacks j:p:3", err)

    def test_unknown_id(self):
        """존재하지 않는 차로 ID 검출"""
        doc = good()
        by_id(doc, "r:a:f:0")["next"] = ["j:p:9"]
        doc["exits"].append("r:c:f:0")
        code, summary, err = self.run_file(doc)
        self.assertEqual(code, 1)
        self.assertIn("r:a:f:0.next names 'j:p:9'", err)
        self.assertIn("names 'r:c:f:0'", err)

    def test_gap_and_group(self):
        """차로 경계의 틈과 잘못된 연결 그룹 검출"""
        doc = good()
        j = by_id(doc, "j:p:3")
        j["points"] = [[p[0], p[1] + 2.0, p[2]] for p in j["points"]]   # 2 m beside the lane end, no next_offset_m
        by_id(doc, "r:a:f:1")["lanes_in_group"] = 3
        code, summary, err = self.run_file(doc)
        self.assertEqual(code, 1)
        self.assertIn("gap 2.00 m without next_offset_m", err)
        self.assertIn("2 side lanes but lanes_in_group [2, 3]", err)
        # The same gap with its offset written is a blended joint and passes (the group still fails).
        by_id(doc, "r:a:f:1")["lanes_in_group"] = 2
        by_id(doc, "r:a:f:1")["next_offset_m"] = [2.0]
        j["next_offset_m"] = [2.0]
        code, summary, err = self.run_file(doc)
        self.assertEqual(code, 0, err)
        self.assertEqual(summary["next_offsets"], 2)

    def test_no_route(self):
        """출발지와 도착지가 연결되지 않은 경로 거부"""
        doc = good()
        for lid in ("j:p:3",):
            by_id(doc, lid)["on_route"] = False
            by_id(doc, lid)["route_item"] = False
        code, summary, err = self.run_file(doc)
        self.assertEqual(code, 1)
        self.assertIn("no path from the start to the end", err)

    def test_lane_change_needed(self):
        # The curve starts from the left lane's end instead, the right lane drops, and the strip is
        # entered on the right lane only (the left lane starts beside it, a lane gain). Only the left
        # lane reaches the curve, so there is no path along next through on_route lanes (docs/37,
        # --strict); through route_item lanes it takes one lane change and passes.
        """차로 변경이 필요한 경로와 직진 가능한 경로 구별"""
        doc = good()
        a0, a1, j = by_id(doc, "r:a:f:0"), by_id(doc, "r:a:f:1"), by_id(doc, "j:p:3")
        a1["next"], a0["next"], j["prev"] = [], ["j:p:3"], ["r:a:f:0"]
        j["points"] = line(40, 2.25, 52, -2.25, 1.5)
        j["length_m"] = round(sum(((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5 for a, b in zip(j["points"], j["points"][1:])), 2)
        a1["on_route"] = False   # lanes_ok: only the lane that reaches the curve
        doc["entries"] = ["r:a:f:1"]   # the left lane starts beside the right one (a lane gain), so traffic comes in on the right
        code, summary, err = self.run_file(doc)
        self.assertEqual(code, 0, err)
        self.assertFalse(summary["route_path_next_only"])
        self.assertEqual(summary["route_path_lane_changes"], 1)
        code, summary, err = self.run_file(doc, "--strict")
        self.assertEqual(code, 1)
        self.assertIn("no path along next through on_route lanes only", err)

    def test_not_a_lane_graph(self):
        """좌표나 차로 정의가 누락된 입력 거부"""
        doc = copy.deepcopy(good())
        doc["version"] = 2
        del doc["lanes"][0]["points"]
        code, summary, err = self.run_file(doc)
        self.assertEqual(code, 1)
        self.assertIn("version is 2", err)
        self.assertIn("r:a:f:0: points missing", err)


if __name__ == "__main__":
    unittest.main()
