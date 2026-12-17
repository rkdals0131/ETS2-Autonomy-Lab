"""C1 경로의 연결·통행·차체 여유 검사.

검증 수준: 단위 시험
[지도 검사](map_sanity.py)
"""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parent))
from map_sanity import audit


def strip():
    return [dict(id=str(i), item=str(i), kind="road", width_m=4.5, length_m=30.,
                 points=[[i*30., 0], [(i+1)*30., 0]], on_route=True, route_item=True,
                 next=[str(i+1)] if i < 2 else [], prev=[str(i-1)] if i else [])
            for i in range(3)]


def check(lanes):
    return audit(dict(lanes=lanes), [2., 0., 0.], [85., 0.])


class MapSanityTest(unittest.TestCase):
    def test_player_route(self):
        """AI의 연결이 남아도 플레이어 벽 또는 단절을 통과할 수 없다.
        [단위 시험](../../../docs/requirements.md#req-ets-route)"""
        lanes = strip()
        self.assertTrue(check(lanes)["ok"])
        lanes[1]["player_blocked"] = dict(s=10, scheme="dead end")
        self.assertIn("unreachable", check(lanes)["counts"])
        lanes = strip()
        lanes[1]["next"].clear()
        lanes[2]["prev"].clear()
        self.assertFalse(check(lanes)["ok"])

    def test_references(self):
        """누락된 연결·비대칭 인접·중복 위치와 범위 밖 정지선을 구별한다."""
        lanes = strip()
        lanes[0].update(right="1", left="ghost", stop_lines=[dict(s=35)])
        lanes[1]["points"].append(lanes[1]["points"][-1])
        result = check(lanes)
        self.assertFalse(result["ok"])
        self.assertTrue({"asymmetric_right", "missing_left", "stop_reference", "duplicate_point"}
                        <= result["counts"].keys())

    def test_trailer_clearance(self):
        """접속부 폭 축소와 작은 회전 반경은 실제 궤적 재검토 대상으로 남긴다."""
        lanes = strip()
        lanes[1].update(width_m=2.4, points=[[30, 0], [33, 3], [36, 0], [60, 0]])
        result = check(lanes)
        self.assertTrue(result["ok"])
        self.assertTrue({"narrowing", "clearance", "turn_radius"} <= result["counts"].keys())

    def test_exit_from_curve(self):
        """교차로를 벗어날 때 직선 차로 안으로 돌아오지 못한 트레일러 후미를 경고한다."""
        lanes = strip()
        lanes[1].update(kind="junction", points=[[30, 0], [48, 3], [59, 0], [60, 0]])
        self.assertIn("junction_exit", check(lanes)["counts"])
        lanes[1].update(points=[[30, 0], [60, 0]])
        self.assertNotIn("junction_exit", check(lanes)["counts"])
        self.assertIn("corridor_step", check(lanes)["counts"])

    def test_item_route(self):
        """초기 C1 경로에 GPS 점열이 없을 때도 그래프의 목적지까지 통행성을 검사한다."""
        from unittest.mock import patch
        from map_sanity import check_run
        lanes = strip()
        graph = dict(lanes=lanes, route={"goal": [85., 0.]})
        row = dict(args=["--graph", "g", "--start", "2,0,0", "--route", "r"])
        with patch("map_sanity.load", side_effect=[graph, {"items": [{"uid": "2"}]}]):
            self.assertTrue(check_run(row)["ok"])

    def test_short_approach(self):
        """위상상 도달해도 두 번 점등할 거리가 없는 출발 차로를 경고한다."""
        lanes = strip()
        lanes[0].update(on_route=False, right="1")
        lanes[1].update(on_route=False, left="0", right="2")
        lanes[2].update(left="1")
        self.assertIn("spawn_exit", check(lanes)["counts"])

    def test_spawn_and_signals(self):
        """차체가 정지선을 이미 넘은 스폰과 반대 방향 스폰을 거부한다."""
        lanes = strip()
        lanes[0]["semaphores"] = [dict(s=5, s_locator=4)]
        self.assertIn("spawn_stop", check(lanes)["counts"])
        self.assertIn("spawn", audit(dict(lanes=lanes), [2., 0., 180.], [85., 0.])["counts"])
