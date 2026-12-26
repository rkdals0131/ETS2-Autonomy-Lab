"""The converter's samples (bag_scene.py) against facts from the drive logs and the S61 extraction.
From apps/learn, after converting the recordings into runs/regression:
    .venv-cuda\\Scripts\\python -m unittest -v bev.test_bag_facts
A recording that is not converted is skipped.

Sources of the expected values (none of them is this converter):
- research/drive_reference/out/barrier_events.json (S61, from the bag's receive times) and the
  2026-12-07 02:18 drive notes: company gate barrier (prefab_uid 0) at world (-1962.5, 8319.1),
  closed from 02:17:40.07, opening 02:18:30.49, open 4.97 s later (02:18:35.46), closing 02:18:42.64,
  closed 4.97 s later (02:18:47.61). The truck heading the barrier's yaw (-1.57 rad), hit it at
  about 02:18:31.3 at about (-1965, 8325), 52 km/h to 0 in 0.16 s. At the opening the front bumper was
  13.7 m short of the barrier and 2.2 m to its side.
- bridge/recordings/logs/20261207-021016/planner.log (local times; distances from the front bumper,
  planner_node.cpp):
    02:11:02.827 Stop in force: traffic_light 456b66b0d36c382b:1 at s=47.4, 29.2 m ahead at 22.3 km/h (red)
    02:13:10.114 Stop in force: yield 456b66b063ec11f8 at s=230.6, 6.9 m ahead at 0.0 km/h

검증 수준: 구성요소 시험
"""
import contextlib
import json
import math
import pathlib
import unittest

HERE = pathlib.Path(__file__).resolve().parent
GAME = HERE.parent / "runs" / "regression"
BAG = "20261207-021022-6a40681f"
BARRIER = (-1962.5, 8319.1)
FRONT_M = 4.66


def seconds(clock):
    h, m, s = clock.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)


def samples(name):
    path = GAME / name / "samples.jsonl"
    if not path.exists():
        raise unittest.SkipTest(f"{name} is not converted")
    with path.open(encoding="utf-8") as f:
        for line in f:
            if line.strip():
                yield json.loads(line)


def ego_frame(pose, x, y):
    """World point in the frame of pose (x, y, yaw): x forward, y left."""
    dx, dy = x - pose[0], y - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return dx * c + dy * s, -dx * s + dy * c


def nearest(samples, clock):
    w = seconds(clock)
    return min(samples, key=lambda s: abs(seconds(s["clock"]) - w))


def barrier_row(sample):
    """The semaphore row at the barrier's place (world position through the sample's pose), or None."""
    bx, by = ego_frame(sample["pose"], *BARRIER)
    rows = [r for r in sample.get("semaphores") or [] if r[3] == 2 and math.hypot(r[0] - bx, r[1] - by) < 0.1]
    return rows[0] if rows else None


class DoubleTrailerTest(unittest.TestCase):
    def test_last_frame_before_pause(self):
        """The two connected bodies and the traffic message preceded the first paused state.
        The paused frames repeated this simulation stamp with unavailable trailer poses for six seconds.
        """
        rows = samples("20261213-014145-c8320b7b")
        with contextlib.closing(rows):
            frame = next(s for s in rows if s["stamp_s"] == 4041.505)
        self.assertLess(frame["log_time"], 1797095719.271362)
        self.assertIsNotNone((frame["ego"]["trailer"] or {}).get("second"))


class BarrierTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.samples = list(samples(BAG))

    def test_states_through_the_opening(self):
        """Every sample from 02:17:41 to 02:18:50 with the barrier within 150 m (recorded C7 semaphores; 145 m
        from the sample's pose, a margin for the pose's rounding) lists it with the state of its
        interval; samples within 0.5 s of a change may show either side (the sample grid is 0.5 s)."""
        changes = [(seconds("02:17:40.07"), 1), (seconds("02:18:30.49"), 2), (seconds("02:18:35.46"), 3),
                   (seconds("02:18:42.64"), 0), (seconds("02:18:47.61"), 1)]
        checked = 0
        for s in self.samples:
            t = seconds(s["clock"])
            if not seconds("02:17:41") <= t <= seconds("02:18:50"):
                continue
            if math.hypot(s["pose"][0] - BARRIER[0], s["pose"][1] - BARRIER[1]) > 145:
                continue
            row = barrier_row(s)
            self.assertIsNotNone(row, s["clock"])
            want = [state for when, state in changes if when <= t][-1]
            near = [state for when, state in changes if abs(when - t) < 0.5]
            self.assertIn(row[4], [want] + near, s["clock"])
            checked += 1
        self.assertGreater(checked, 40)

    def test_first_opening_sample(self):
        """The first sample showing 'opening' is within 0.5 s after 02:18:30.49 (the bag-time
        extraction) and the last 'closed' one within 0.5 s before it."""
        rows = [(seconds(s["clock"]), barrier_row(s)) for s in self.samples
                if seconds("02:18:20") <= seconds(s["clock"]) <= seconds("02:18:40")]
        first = min(t for t, r in rows if r is not None and r[4] == 2)
        last_closed = max(t for t, r in rows if r is not None and r[4] == 1 and t < first)
        self.assertLessEqual(abs(first - seconds("02:18:30.49")), 0.5)
        self.assertLess(last_closed, seconds("02:18:30.49") + 0.05)

    def test_position_at_the_opening(self):
        """At 02:18:30.49 the bumper was 13.7 m short of the barrier and 2.2 m to its side: the barrier
        row at x = 13.7 + 4.66 = 18.4 m, |y| = 2.2 m. The nearest sample is up to 0.25 s away at 14.4 m/s,
        so x within 3.6 + 0.5 m, |y| within 0.5 m."""
        s = nearest(self.samples, "02:18:30.49")
        row = barrier_row(s)
        self.assertLess(abs(row[0] - (13.7 + FRONT_M)), 4.1, (s["clock"], row))
        self.assertLess(abs(abs(row[1]) - 2.2), 0.5, (s["clock"], row))

    def test_the_hit(self):
        """Before 02:18:31.3 the truck goes about 52 km/h; after it, it stands at about (-1965, 8325) with
        the barrier about (8325 - 8319.1, 1965 - 1962.5) = (5.9, 2.5) m away in its frame (heading
        -pi/2: forward is world -y, left is world +x). 'About' taken as 1.5 m."""
        before = [s for s in self.samples if seconds("02:18:30.3") <= seconds(s["clock"]) < seconds("02:18:31.2")]
        after = [s for s in self.samples if seconds("02:18:31.5") <= seconds(s["clock"]) <= seconds("02:18:33")]
        self.assertTrue(before and after)
        for s in before:
            self.assertGreater(s["ego"]["v"] * 3.6, 45, s["clock"])
        for s in after:
            self.assertLess(abs(s["ego"]["v"]), 1.0, s["clock"])
            self.assertLess(math.hypot(s["pose"][0] + 1965, s["pose"][1] - 8325), 1.5, s["clock"])
            self.assertLess(abs(s["pose"][2] + math.pi / 2), 0.05, s["clock"])
            row = barrier_row(s)
            self.assertLess(math.hypot(row[0] - 5.9, row[1] - 2.5), 1.5, (s["clock"], row))

    def test_stop_line_drawn_on_the_lane(self):
        """In the rasterized grid at the opening, the barrier's stop line (must) crosses the truck's own
        lane ahead: stop_must cells at y = 0 between x = 14 and 23 m (the row's x 18.4 +- 4.1 above)."""
        from bev import grid as G
        s = nearest(self.samples, "02:18:30.49")
        g, _ = G.rasterize(s)
        j = G.cell_of(0.0, 0.0)[1]
        i0, i1 = G.cell_of(14.0, 0.0)[0], G.cell_of(23.0, 0.0)[0]
        self.assertTrue(g[5][i0:i1 + 1, j].any())
        self.assertFalse(g[6][i0:i1 + 1, j].any())


class PlannerLogTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.samples = list(samples(BAG))

    def test_red_light_stop(self):
        """02:11:02.827: traffic light 456b66b0d36c382b:1 red, 29.2 m ahead at 22.3 km/h (6.2 m/s).
        drive_speed was not armed then (Decision: standby), and the planner measures from base_link + 6 m
        when the assist gives no front bumper (planner_node.cpp gap_front_m); from the real bumper
        (4.66 m, AssistState truck_front_m while armed) that is 29.2 + 6 - 4.66 = 30.5 m. The nearest
        sample is later by dt (under 0.25 s): 30.5 - 6.2 dt, +- 1.0 m. Reason 1, and the light is in
        lights (red: 2) with that key at the same distance."""
        s = nearest(self.samples, "02:11:02.827")
        dt = seconds(s["clock"]) - seconds("02:11:02.827")
        self.assertLess(abs(dt), 0.25)
        want, tol = 30.5 - 6.2 * dt, 1.0
        self.assertEqual(s["stop"]["reason"], 1, s["stop"])
        self.assertLess(abs(s["stop"]["distance_m"] - want), tol, s["stop"])
        key = ["456b66b0d36c382b", 1]
        self.assertIn(key, s["light_ids"])
        row = s["lights"][s["light_ids"].index(key)]
        self.assertEqual(row[1], 2)
        self.assertLess(abs(row[0] - want), tol)

    def test_yield_stop(self):
        """02:13:10.114: yield at 456b66b063ec11f8, 6.9 m ahead, standing. The first sample at or after it
        (the stop topic is 10 Hz, the truck stands): reason 4 and 6.9 +- 0.5 m."""
        w = seconds("02:13:10.114")
        s = min((x for x in self.samples if seconds(x["clock"]) >= w), key=lambda x: seconds(x["clock"]))
        self.assertLess(seconds(s["clock"]) - w, 0.6)
        self.assertEqual(s["stop"]["reason"], 4, s["stop"])
        self.assertLess(abs(s["stop"]["distance_m"] - 6.9), 0.5, s["stop"])


if __name__ == "__main__":
    unittest.main()
