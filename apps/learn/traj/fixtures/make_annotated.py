"""Writes the hand-made C7 annotated fixtures (docs/42) next to this file:

    annotated/junction-a/  samples.meta.json and two lines: a left turn behind a red light (t 12.0) and a
                    right turn waiting to yield (t 12.5, with a field C7 does not know)
    annotated/straight-b/  samples.meta.json and one line: a lane change to the left behind a lead (t 30.0)

Run from apps/learn: .venv-cuda/Scripts/python traj/fixtures/make_annotated.py. The values are chosen by hand
(test_traj.py checks them); the futures are analytic (every 0.1 s for 8 s, six columns with the
hitch). The basic fixtures beside them are real sim_city lines (apps/sim/out/batch).
"""
import json
import math
import pathlib

HERE = pathlib.Path(__file__).resolve().parent


def r(x, d=3):
    return round(float(x), d)


def path_point(s, turn, radius=15.0, straight=30.0):
    """The route of a turn: straight to `straight` m, a quarter circle of `radius` (turn +1 left,
    -1 right), then straight."""
    if s <= straight:
        return s, 0.0
    a = (s - straight) / radius
    if a <= math.pi / 2:
        return straight + radius * math.sin(a), turn * radius * (1 - math.cos(a))
    rest = s - straight - radius * math.pi / 2
    return straight + radius, turn * (radius + rest)


def meta(name, seed):
    return {"format": "ets2-scene-samples", "version": 2, "map": name, "seed": seed, "commit": "fixture",
            "sample_every_s": 0.5, "future_step_s": 0.1, "future_s": 8.0, "past_step_s": 0.5, "past_s": 1.0,
            "teacher": {"behavior_xml_sha256": "fixture", "options": {"signals": True, "yields": True}},
            "lateral": "hand-made fixture (test_traj.py)"}


def junction_a():
    route = [[r(x, 2), r(y, 2)] for x, y in (path_point(s, +1) for s in range(-20, 121, 2))]
    arc = [[r(x, 2), r(y, 2)] for x, y in (path_point(s, +1) for s in range(30, 54, 2))]
    stop_at = 21.8
    a_brake = 8.0 ** 2 / (2 * stop_at)          # stops with the front bumper on the line
    future = []
    for k in range(1, 81):
        t = 0.1 * k
        tt = min(t, 8.0 / a_brake)
        s = 8.0 * tt - 0.5 * a_brake * tt * tt
        future.append([r(t, 2), r(s), 0.0, 0.0, r(max(0.0, 8.0 - a_brake * t)), r(0.01 * (1 - t / 8), 4)])
    line_a = {
        "v": 2, "t": 12.0,
        "ego": {"v": 8.0, "a": -1.2, "yaw_rate": 0.0, "hitch": 0.01, "steer": 0.0, "set_speed": 16.67, "speed_limit": 13.89,
                "lever": -1, "lane_change": {"state": "none", "side": 0}, "trailer": {"c_m": 0.6, "l2_m": 7.7, "length_m": 13.6}},
        "route": route,
        "lanes": [
            {"id": "r:aaaa:f:0", "rel": 0, "on_route": True, "kind": "road", "width_m": 3.5, "speed_limit": 13.89,
             "pts": [[float(x), 0.0] for x in range(-20, 31, 2)]},
            {"id": "r:aaaa:f:1", "rel": -1, "on_route": False, "kind": "road", "width_m": 3.5, "speed_limit": 13.89,
             "pts": [[float(x), 3.5] for x in range(-20, 31, 2)]},
            {"id": "j:bbbb:3", "rel": None, "on_route": True, "kind": "junction", "width_m": 3.5, "speed_limit": -1, "pts": arc},
            {"id": "r:cccc:b:0", "rel": None, "on_route": False, "kind": "road", "width_m": 3.25, "speed_limit": 13.89,
             "pts": [[40.0, float(y)] for y in range(-40, 41, 2)]},
        ],
        "objects": [[25.0, 3.4, 0.0, 6.5, 4.5, 1.9, 0.3, 0, 11], [45.0, -10.0, 1.5708, 7.0, 13.6, 2.5, 0.0, 2, 12],
                    [-15.0, 0.1, 0.0, 8.2, 4.2, 1.8, -0.5, 0, 13], [10.0, -6.0, 0.0, 0.0, 4.4, 1.8, 0.0, 3, 14]],
        "objects_past": {"11": [[-1.0, 18.6, 3.4, 0.0, 6.3], [-0.5, 21.8, 3.4, 0.0, 6.4]],
                         "12": [[-0.5, 45.0, -13.5, 1.5708, 7.0]],
                         "13": [[-1.0, -23.4, 0.1, 0.0, 8.6], [-0.5, -19.2, 0.1, 0.0, 8.4]]},
        "stop": {"reason": 1, "distance_m": stop_at},
        "lights": [[stop_at, 2, 12.5]],
        "junctions": [{"d_m": 26.0, "turn": "left", "stop_sign": False, "give_way_sign": False,
                       "conflicts": [[33.5, 32.0, 6.0, 10, 12], [38.0, 40.0, 12.0, 10, 10]]}],
        "goal": {"d_m": 640.0, "x": 300.0, "y": 410.0},
        "decision": "keep lane; traffic light: stop (red); turn signal left for the junction",
        "teacher": {"want_side": 0, "yield_wait": False},
        "future": future,
    }
    route_c = [[r(x, 2), r(y, 2)] for x, y in (path_point(s, -1, radius=12.0, straight=2.0) for s in range(-20, 121, 2))]
    future_c = []
    for k in range(1, 81):
        t = 0.1 * k
        if t <= 2.0:
            s, v = 0.0, 0.0                       # waiting to yield for 2 s
        else:
            s, v = 0.5 * 1.0 * (t - 2.0) ** 2, 1.0 * (t - 2.0)
        x, y = path_point(s, -1, radius=12.0, straight=2.0)
        a = 0.0 if s <= 2.0 else -min(math.pi / 2, (s - 2.0) / 12.0)
        future_c.append([r(t, 2), r(x), r(y), r(a, 4), r(v), 0.0])
    line_c = {
        "v": 2, "t": 12.5,
        "ego": {"v": 0.0, "a": 0.0, "yaw_rate": 0.0, "hitch": 0.0, "steer": 0.0, "set_speed": 16.67, "speed_limit": -1,
                "lever": 1, "lane_change": {"state": "none", "side": 0}, "trailer": None},
        "route": route_c,
        "lanes": [{"id": "j:dddd:7", "rel": 0, "on_route": True, "kind": "junction", "width_m": 3.0, "speed_limit": -1,
                   "pts": [[r(x, 2), r(y, 2)] for x, y in (path_point(s, -1, radius=12.0, straight=2.0) for s in range(0, 22, 2))]}],
        "objects": [[18.0, 9.0, -1.5708, 9.5, 4.6, 1.9, 0.0, 0, 31]],
        "objects_past": {"31": [[-1.0, 18.0, 18.5, -1.5708, 9.5], [-0.5, 18.0, 13.75, -1.5708, 9.5]]},
        "stop": {"reason": 4, "distance_m": 0.4},
        "lights": [],
        "junctions": [{"d_m": 0.4, "turn": "right", "stop_sign": False, "give_way_sign": True,
                       "conflicts": [[6.0, 8.0, -2.0, 6, 12]]}],
        "goal": None,
        "decision": "keep lane; junction: yield (a vehicle with priority 12 over our 6); turn signal right for the junction",
        "teacher": {"want_side": 0, "yield_wait": True},
        "debug_unknown": {"note": "C7 readers ignore fields they do not know"},
        "future": future_c,
    }
    return [line_a, line_c]


def straight_b():
    future = []
    for k in range(1, 81):
        t = 0.1 * k
        u = min(1.0, t / 4.0)
        y = 3.5 * (3 * u * u - 2 * u ** 3)
        dy = 3.5 * (6 * u - 6 * u * u) / 4.0 if t < 4.0 else 0.0
        future.append([r(t, 2), r(12.0 * t), r(y), r(math.atan2(dy, 12.0), 4), 12.0, 0.0])
    return [{
        "v": 2, "t": 30.0,
        "ego": {"v": 12.0, "a": 0.0, "yaw_rate": 0.0, "hitch": 0.0, "steer": 0.02, "set_speed": 16.67, "speed_limit": 22.22,
                "lever": -1, "lane_change": {"state": "execute", "side": -1}, "trailer": None},
        "route": [[float(x), 3.5] for x in range(-20, 121, 2)],
        "lanes": [{"id": "r:eeee:f:0", "rel": 0, "on_route": True, "kind": "road", "width_m": 3.75, "speed_limit": 22.22,
                   "pts": [[float(x), 3.5] for x in range(-20, 81, 2)]},
                  {"id": "r:eeee:f:1", "rel": 1, "on_route": False, "kind": "road", "width_m": 3.75, "speed_limit": 22.22,
                   "pts": [[float(x), 0.0] for x in range(-20, 81, 2)]}],
        "objects": [[40.0, 3.5, 0.0, 11.0, 4.5, 1.9, 0.0, 0, 21], [12.0, 0.0, 0.0, 9.0, 13.6, 2.5, 0.0, 2, 22]],
        "objects_past": {"21": [[-1.0, 41.0, 3.5, 0.0, 11.0], [-0.5, 40.5, 3.5, 0.0, 11.0]]},
        "stop": {"reason": 0, "distance_m": -1},
        "lights": [],
        "junctions": [],
        "goal": None,
        "decision": "lane change left (overtake): moving over",
        "teacher": {"want_side": -1, "yield_wait": False},
        "future": future,
    }]


def write(folder, lines, m):
    folder = HERE / "annotated" / folder
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "samples.jsonl", "w", newline="\n", encoding="utf-8") as f:
        for line in lines:
            f.write(json.dumps(line, separators=(",", ":")) + "\n")
    with open(folder / "samples.meta.json", "w", newline="\n", encoding="utf-8") as f:
        json.dump(m, f, indent=1)
        f.write("\n")


if __name__ == "__main__":
    write("junction-a", junction_a(), meta("fixture-junction", 7))
    write("straight-b", straight_b(), meta("fixture-straight", 3))
    print("wrote", HERE / "annotated")
