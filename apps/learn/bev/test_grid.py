"""Hand-solved scenes for the C10 v1 rasterizer (grid.py). From apps/learn:
    .venv-cuda\\Scripts\\python -m unittest -v bev.test_grid

Every expected cell set below is worked out by hand from the C10 rules (docs/44), not by calling
the rasterizer. Cell centres: x_c(i) = -39.75 + 0.5 i, y_c(j) = -39.75 + 0.5 j, so
i = (x_c + 39.75) / 0.5 and j = (y_c + 39.75) / 0.5. A centre exactly on a polygon edge or exactly
0.25 m from a line counts (inclusive rules); several scenes put centres there on purpose.

검증 수준: 단위 시험  [grid](grid.py)
"""
import math
import unittest

import numpy as np

from bev import grid as G


def cells(channel):
    """The set of (i, j) where a channel is non-zero."""
    i, j = np.nonzero(channel)
    return set(zip(i.tolist(), j.tolist()))


def block(i0, i1, j0, j1):
    return {(i, j) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1)}


def car(x, y, yaw, v, length=4.5, width=1.8, kind=0, oid=1):
    return [x, y, yaw, v, length, width, 0.0, kind, oid]


class ShapeTest(unittest.TestCase):
    def test_empty_sample(self):
        """No fields at all: 28 zero channels except the tractor box (defaults), 12 x 4 target."""
        g, info = G.rasterize({"v": 3})
        self.assertEqual(g.shape, (28, 320, 160))
        self.assertEqual(g.dtype, np.float32)
        self.assertEqual(float(g[:26].sum()), 0.0)
        self.assertFalse(info["scene_lines"])
        target, known = G.rasterize_target({"v": 3, "objects_future": {}})
        self.assertEqual(target.shape, (12, 4, 320, 160))
        self.assertEqual(known.shape, (12, 320, 160))
        self.assertTrue((known == 1).all())

    def test_cell_of_edges(self):
        """x = -40 is row 0, x just below 120 row 319; y = -40 (40 m right) is column 0."""
        self.assertEqual(G.cell_of(-40.0, -40.0), (0, 0))
        self.assertEqual(G.cell_of(119.99, 39.99), (319, 159))
        self.assertEqual(G.cell_of(0.0, 0.0), (80, 80))
        self.assertIsNone(G.cell_of(120.0, 0.0))
        self.assertIsNone(G.cell_of(0.0, -40.01))


class ObjectTest(unittest.TestCase):
    def test_car_box_axis_aligned(self):
        """Car 4.5 x 1.8 m at (10, 0), yaw 0, 10 m/s: x in [7.75, 12.25], y in [-0.9, 0.9].
        Rows: x_c = 7.75 (i 95, on the rear edge, counts) .. 12.25 (i 104, on the front edge) -> 95..104.
        Columns: y_c in [-0.9, 0.9] -> -0.75, -0.25, 0.25, 0.75 -> j 78..81. 40 cells.
        Velocity (10 cos 0, 10 sin 0) / 20 = (0.5, 0)."""
        g, _ = G.rasterize({"v": 3, "objects": [car(10.0, 0.0, 0.0, 10.0)]})
        expect = block(95, 104, 78, 81)
        self.assertEqual(cells(g[8]), expect)
        for c in (9, 10, 11):
            self.assertEqual(cells(g[c]), set())
        self.assertEqual(cells(g[12]), expect)
        self.assertTrue(np.allclose(g[12][tuple(np.array(sorted(expect)).T)], 0.5))
        self.assertEqual(cells(g[13]), set())

    def test_car_box_rotated_45(self):
        """Car 4.5 x 1.8 m at (30, 10), yaw 45 deg, 4 m/s.
        Centres near (30, 10) sit at offsets dx = 0.25 a, dy = 0.25 b with a, b odd integers
        (x_c(139) = 29.75, x_c(140) = 30.25; the same in y around j 99/100).
        In the box frame u = (dx + dy) / sqrt 2, w = (dy - dx) / sqrt 2:
          |u| <= 2.25  <=>  |a + b| <= 9 sqrt 2 = 12.73  ->  |a + b| <= 12 (a + b is even)
          |w| <= 0.9   <=>  |b - a| <= 3.6 sqrt 2 = 5.09 ->  |b - a| <= 4
        No centre is on an edge (the largest |u| is 3 / sqrt 2 = 2.12, |w| 1 / sqrt 2 = 0.71).
        Count: a + b in {-12, -8, ..., 12} (7 values) needs b - a in {-2, 2}; a + b in {-10, -6, ..., 10}
        (6 values) needs b - a in {-4, 0, 4}: 7 * 2 + 6 * 3 = 32 cells. Cell of (a, b):
        i = 139.5 + a / 2, j = 99.5 + b / 2. E.g. (1, 1) -> (140, 100); (-5, -7) -> (137, 96);
        (7, 5) -> (143, 102). Velocity (4 cos 45, 4 sin 45) / 20 = (0.1414, 0.1414)."""
        g, _ = G.rasterize({"v": 3, "objects": [car(30.0, 10.0, math.pi / 4, 4.0)]})
        expect = set()
        for s in range(-12, 13, 2):
            for d in range(-4, 5, 2):
                a, b = (s - d) // 2, (s + d) // 2
                if a % 2 and b % 2:
                    expect.add((int(139.5 + a / 2), int(99.5 + b / 2)))
        self.assertEqual(len(expect), 32)
        self.assertTrue({(140, 100), (137, 96), (143, 102)} <= expect)
        self.assertEqual(cells(g[8]), expect)
        v = 4 * math.cos(math.pi / 4) / 20
        idx = tuple(np.array(sorted(expect)).T)
        self.assertTrue(np.allclose(g[12][idx], v, atol=1e-6))
        self.assertTrue(np.allclose(g[13][idx], v, atol=1e-6))

    def test_overlap_velocity_nearest_wins(self):
        """Car A (kind 0) at (10, 0) 10 m/s: i 95..104 (as above). Heavy B (kind 1, same size) at
        (12, 0) 20 m/s: x in [9.75, 14.25] -> i 99..108. Both j 78..81.
        Overlap i 99..104: A's centre is nearer the ego (10 m < 12 m) -> vx = 10 / 20 = 0.5.
        i 95..98 (A only) 0.5; i 105..108 (B only) 20 / 20 = 1.0. Car channel A, heavy channel B."""
        g, _ = G.rasterize({"v": 3, "objects": [car(12.0, 0.0, 0.0, 20.0, kind=1, oid=2), car(10.0, 0.0, 0.0, 10.0, oid=1)]})
        self.assertEqual(cells(g[8]), block(95, 104, 78, 81))
        self.assertEqual(cells(g[9]), block(99, 108, 78, 81))
        self.assertTrue(np.allclose(g[12][95:105, 78:82], 0.5))
        self.assertTrue(np.allclose(g[12][105:109, 78:82], 1.0))
        self.assertEqual(cells(g[12]), block(95, 108, 78, 81))

    def test_past_frames_and_parked(self):
        """A parked car (kind 3) id 7 at (-10, 10), yaw 90 deg, still; its past rows at -0.5 and -1.0 s
        at the same place. Box x in [-10.9, -9.1], y in [7.75, 12.25]:
        i: x_c -10.75 .. -9.25 -> 58..61; j: y_c 7.75 (on the edge) .. 12.25 -> 95..104. 40 cells in the
        parked channel of t (11), t - 0.5 (17) and t - 1.0 (23); velocity 0."""
        o = car(-10.0, 10.0, math.pi / 2, 0.0, kind=3, oid=7)
        g, _ = G.rasterize({"v": 3, "objects": [o],
                            "objects_past": {"7": [[-1.0, -10.0, 10.0, math.pi / 2, 0.0], [-0.5, -10.0, 10.0, math.pi / 2, 0.0]]}})
        expect = block(58, 61, 95, 104)
        for c in (11, 17, 23):
            self.assertEqual(cells(g[c]), expect)
        for c in (8, 9, 10, 14, 15, 16, 20, 21, 22, 12, 13, 18, 19, 24, 25):
            self.assertEqual(cells(g[c]), set())


class MapTest(unittest.TestCase):
    def test_lane_band_and_centre(self):
        """One straight lane on y = 0, points x = 0, 2, ..., 10, width 3.5, not on the route, kind road.
        Band x in [0, 10], y in [-1.75, 1.75]: i x_c 0.25..9.75 -> 80..99; j y_c -1.75 (on the edge)
        .. 1.75 -> 76..83. 20 * 8 = 160 cells in drivable; route and junction empty.
        Centre line: y_c within 0.25 of y = 0 -> y_c = +-0.25 (exactly 0.25 counts) -> j 79, 80;
        x_c 0.25..9.75 lie over the segment; x_c = -0.25 is 0.35 from (0, 0) and 10.25 0.35 from
        (10, 0), so no end cells. 40 cells."""
        lane = {"id": "a", "rel": 0, "on_route": False, "kind": "road", "width_m": 3.5, "speed_limit": -1,
                "pts": [[x, 0.0] for x in range(0, 11, 2)]}
        g, _ = G.rasterize({"v": 3, "lanes": [lane]})
        self.assertEqual(cells(g[0]), block(80, 99, 76, 83))
        self.assertEqual(cells(g[1]), set())
        self.assertEqual(cells(g[2]), set())
        self.assertEqual(cells(g[3]), block(80, 99, 79, 80))

    def test_route_band_with_corner(self):
        """A route lane (on_route, kind junction) with a corner: (0, 0) -> (4, 0) -> (4, 4), width 2.
        Rectangle 1: x in [0, 4], y in [-1, 1] -> i 80..87 (x_c 0.25..3.75), j 78..81 (32 cells).
        Rectangle 2: x in [3, 5], y in [0, 4] -> i 86..89 (x_c 3.25..4.75), j 80..87 (32 cells).
        They share i 86..87 x j 80..81 (4 cells): union 60. The outer corner x in (4, 5], y in [-1, 0)
        (i 88..89, j 78..79) is not covered (the band is the union of the rectangles only).
        A second lane, not on the route, on y = 20 (x 0..10): drivable only."""
        route_lane = {"id": "r", "on_route": True, "kind": "junction", "width_m": 2.0, "pts": [[0, 0], [4, 0], [4, 4]]}
        other = {"id": "o", "on_route": False, "kind": "road", "width_m": 2.0, "pts": [[0, 20], [10, 20]]}
        g, _ = G.rasterize({"v": 3, "lanes": [route_lane, other]})
        union = block(80, 87, 78, 81) | block(86, 89, 80, 87)
        self.assertEqual(len(union), 60)
        self.assertEqual(cells(g[1]), union)
        self.assertEqual(cells(g[2]), union)
        self.assertTrue((88, 78) not in cells(g[0]))
        # Other lane: x in [0, 10] -> i 80..99; y in [19, 21] -> y_c 19.25..20.75 -> j 118..121.
        self.assertEqual(cells(g[0]), union | block(80, 99, 118, 121))

    def test_road_edge_from_scene_lines(self):
        """scene_lines edge on y = -5 from x = 0 to 10 and a 'lane' line on y = 5 (not drawn).
        y_c within 0.25 of -5: -5.25 and -4.75 -> j 69, 70; i 80..99. 'lane' lines are not edges."""
        g, info = G.rasterize({"v": 3, "scene_lines": [{"kind": "edge", "pts": [[0, -5], [10, -5]]},
                                                       {"kind": "lane", "pts": [[0, 5], [10, 5]]}]})
        self.assertTrue(info["scene_lines"])
        self.assertEqual(cells(g[4]), block(80, 99, 69, 70))

    def test_static_yard_outline_and_wall(self):
        """yard_outline and wall pass ndarray points into draw_lines -> _pts (regression test)."""
        g, _ = G.rasterize({"v": 3, "static": [
            {"kind": "yard_outline", "pts": [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]},
            {"kind": "wall", "pts": [[20.0, -5.0], [20.0, 5.0]]},
        ]})
        self.assertGreater(g[7].sum(), 0.0)
        self.assertIn((120, 80), cells(g[7]))


class StopTest(unittest.TestCase):
    LANE = {"id": "l", "on_route": True, "kind": "road", "width_m": 4.0, "pts": [[x, 0.0] for x in range(-20, 61, 2)]}

    def test_closed_barrier_projected_onto_lane(self):
        """Lane on y = 0 (x -20..60), width 4. A closed barrier (kind 2, state 1) at (20.1, 3.0):
        the nearest centreline point is (20.1, 0), 3 m away (within 5 m), so the stop line is the
        segment x = 20.1, y in [-2, 2]. Rows: x_c 20.25 is 0.15 away (i 120); 19.75 is 0.35 (no).
        Columns: y_c -1.75..1.75 (j 76..83); at the ends the cap allows |y_c| up to
        2 + sqrt(0.25^2 - 0.15^2) = 2.2, and y_c = 2.25 is beyond. 8 cells, stop_must only.
        The same barrier opening (state 2) is still must; open (3) goes to stop_go."""
        for state, channel in ((1, 5), (2, 5), (0, 5), (4, 5), (3, 6)):
            g, _ = G.rasterize({"v": 3, "lanes": [self.LANE], "semaphores": [[20.1, 3.0, 0.0, 2, state, -1.0]]})
            self.assertEqual(cells(g[channel]), block(120, 120, 76, 83), state)
            self.assertEqual(cells(g[11 - channel]), set(), state)

    def test_barrier_far_from_lanes_is_a_disc(self):
        """A closed barrier at (90, 10): the lane ends at x = 60, more than 5 m away -> a disc of 1 m.
        Centres around (90, 10) at offsets (+-0.25 | +-0.75, +-0.25 | +-0.75):
        0.25^2 + 0.25^2 = 0.125 <= 1 (4 cells), 0.25^2 + 0.75^2 = 0.625 <= 1 (8 cells),
        0.75^2 + 0.75^2 = 1.125 > 1, 1.25^2 > 1. 12 cells around i 259/260, j 99/100."""
        g, _ = G.rasterize({"v": 3, "lanes": [self.LANE], "semaphores": [[90.0, 10.0, 0.0, 2, 1, -1.0]]})
        expect = block(259, 260, 98, 101) | block(258, 261, 99, 100)
        self.assertEqual(len(expect), 12)
        self.assertEqual(cells(g[5]), expect)

    def test_route_light_at_its_route_distance(self):
        """Route on y = 0 from x = -20 to 120 every 2 m, front bumper 4 m ahead of base_link.
        A red light (state 2) 10 m ahead of the bumper on the route: stop line at x = 14,
        across the lane (width 4): y in [-2, 2]. x_c 13.75 (i 107) and 14.25 (i 108) are exactly
        0.25 away (count); the end caps add nothing at that offset. j 76..83: 16 cells.
        Its lamp head (16, -6) is in semaphores with the same key, so it is not drawn again (it
        would otherwise be a disc: 6 m from the lane). A green light with another key at (40, 3)
        projects onto the lane at x = 40: x_c 39.75 and 40.25 (0.25 away) -> i 159, 160, j 76..83."""
        sample = {"v": 3, "lanes": [self.LANE], "route": [[x, 0.0] for x in range(-20, 121, 2)],
                  "ego": {"size": {"length_m": 7.0, "width_m": 2.5, "front_m": 4.0, "rear_m": 3.0}},
                  "lights": [[10.0, 2, 5.0]], "light_ids": [["p", 1]],
                  "semaphores": [[16.0, -6.0, 0.0, 1, 2, 5.0], [40.0, 3.0, 0.0, 1, 8, 7.0]],
                  "semaphore_ids": [["p", 1], ["q", 2]]}
        g, _ = G.rasterize(sample)
        self.assertEqual(cells(g[5]), block(107, 108, 76, 83))
        self.assertEqual(cells(g[6]), block(159, 160, 76, 83))

    def test_amber_to_green_and_off_are_not_drawn(self):
        """C10 lists red, amber to red (must) and green (go) only: states 0, 4 and 32 draw nothing."""
        for state in (0, 4, 32):
            g, _ = G.rasterize({"v": 3, "lanes": [self.LANE], "semaphores": [[20.1, 3.0, 0.0, 1, state, 1.0]]})
            self.assertEqual(g[5].sum() + g[6].sum(), 0.0, state)


class EgoTest(unittest.TestCase):
    SIZE = {"length_m": 7.0, "width_m": 2.5, "front_m": 5.0, "rear_m": 2.0}

    def test_tractor_box(self):
        """front 5, rear 2, width 2.5: x in [-2, 5] -> x_c -1.75 .. 4.75 -> i 76..89 (x_c = -2.25 and
        5.25 are outside); y in [-1.25, 1.25] -> y_c -1.25 (on the edge) .. 1.25 -> j 77..82. 84 cells."""
        g, _ = G.rasterize({"v": 3, "ego": {"size": self.SIZE, "trailer": None}})
        self.assertEqual(cells(g[26]), block(76, 89, 77, 82))
        self.assertEqual(cells(g[27]), set())

    def test_trailer_straight(self):
        """c_m 0.5 (fifth wheel 0.5 m behind base_link), trailer front 1.5 m ahead of the kingpin,
        length 13.5, width 2.5, hitch 0: the box spans x in [-0.5 - 12, -0.5 + 1.5] = [-12.5, 1.0],
        y in [-1.25, 1.25]. i: x_c -12.25 (i 55) .. 0.75 (i 81); x_c = -12.75 and 1.25 are outside.
        j 77..82 (edges count). 27 * 6 = 162 cells. l2_m (kingpin to axle) does not place the box."""
        ego = {"size": self.SIZE, "hitch": 0.0,
               "trailer": {"c_m": 0.5, "l2_m": 7.9, "length_m": 13.5, "width_m": 2.5, "front_m": 1.5}}
        g, _ = G.rasterize({"v": 3, "ego": ego})
        self.assertEqual(cells(g[27]), block(55, 81, 77, 82))

    def test_trailer_hitch_minus_90(self):
        """hitch = tractor yaw - trailer yaw = -90 deg: the trailer heads +90 deg (to the ego's left).
        Kingpin (-0.5, 0); trailer front at (-0.5, 1.5), rear end at (-0.5, -12); half width 1.25 in x.
        Box x in [-1.75, 0.75] -> i 76..81 (edges count); y in [-12, 1.5] -> y_c -11.75 (j 56) ..
        1.25 (j 82). 6 * 27 = 162 cells."""
        ego = {"size": self.SIZE, "hitch": -math.pi / 2,
               "trailer": {"c_m": 0.5, "l2_m": 7.9, "length_m": 13.5, "width_m": 2.5, "front_m": 1.5}}
        g, _ = G.rasterize({"v": 3, "ego": ego})
        self.assertEqual(cells(g[27]), block(76, 81, 56, 82))


class TargetTest(unittest.TestCase):
    def test_future_that_ends_early(self):
        """Car id 5 at (10, 0) now, 10 m/s; its record: 0.5 s at (15, 0), 1.0 s at (20, 0), then nothing.
        Frame 0 (0.5 s): x in [12.75, 17.25] -> i 105..114, j 78..81; frame 1: x in [17.75, 22.25] ->
        i 115..124. Frames 2..11: no occupancy, and known = 0 on the last box (frame 1's cells),
        1 elsewhere. vx 10 / 20 = 0.5 on the occupied cells; heavy channel empty (a car).
        A parked car id 7 at (-10, 10) (yaw 90 deg) listed now but absent from objects_future: its record
        ends at t, so every frame has known 0 on its box (i 58..61, j 95..104) and no occupancy."""
        sample = {"v": 3,
                  "objects": [car(10.0, 0.0, 0.0, 10.0, oid=5), car(-10.0, 10.0, math.pi / 2, 0.0, kind=3, oid=7)],
                  "objects_future": {"5": [[0.5, 15.0, 0.0, 0.0, 10.0], [1.0, 20.0, 0.0, 0.0, 10.0]]}}
        target, known = G.rasterize_target(sample)
        self.assertEqual(cells(target[0, 0]), block(105, 114, 78, 81))
        self.assertEqual(cells(target[1, 0]), block(115, 124, 78, 81))
        self.assertTrue(np.allclose(target[0, 2][105:115, 78:82], 0.5))
        self.assertEqual(cells(target[0, 1]), set())
        parked = block(58, 61, 95, 104)
        for k in range(12):
            self.assertEqual(cells(1 - known[k]), (parked if k < 2 else parked | block(115, 124, 78, 81)), k)
            if k >= 2:
                self.assertEqual(float(target[k].sum()), 0.0, k)

    def test_heavy_and_future_info(self):
        """A truck (kind 1) id 9 not listed now (entering later) with objects_future_info [12, 2.5, 1]:
        at 6.0 s (frame 11) at (50, -10), yaw 0, 15 m/s: x in [44, 56] -> i 168..191; y in [-11.25, -8.75]
        -> y_c -11.25 (j 57, on the edge) .. -8.75 (j 62). Both the all and heavy channels; vx 0.75."""
        sample = {"v": 3, "objects": [], "objects_future": {"9": [[6.0, 50.0, -10.0, 0.0, 15.0]]},
                  "objects_future_info": {"9": [12.0, 2.5, 1]}}
        target, known = G.rasterize_target(sample)
        expect = block(168, 191, 57, 62)
        self.assertEqual(cells(target[11, 0]), expect)
        self.assertEqual(cells(target[11, 1]), expect)
        self.assertTrue(np.allclose(target[11, 2][168:192, 57:63], 0.75))
        self.assertEqual(float(target[:11].sum()), 0.0)
        self.assertTrue((known == 1).all())


class CacheTest(unittest.TestCase):
    def test_pack_round_trip(self):
        """cache.pack / unpack gives back the grids of the overlap and early-end scenes above: the 0/1
        planes exactly, velocities to float16 (0.5 and 1.0 are exact in float16)."""
        from bev import cache as C
        sample = {"v": 3, "objects": [car(12.0, 0.0, 0.0, 20.0, kind=1, oid=2), car(10.0, 0.0, 0.0, 10.0, oid=1)],
                  "objects_future": {"1": [[0.5, 15.0, 0.0, 0.0, 10.0], [1.0, 20.0, 0.0, 0.0, 10.0]]},
                  "lanes": [{"id": "a", "on_route": True, "kind": "road", "width_m": 3.5, "pts": [[0, 0], [10, 0]]}]}
        g, _ = G.rasterize(sample)
        t, k = G.rasterize_target(sample)
        g2, t2, k2 = C.unpack(C.pack(g, t, k))
        self.assertTrue(np.array_equal(g, g2))
        self.assertTrue(np.array_equal(t, t2))
        self.assertTrue(np.array_equal(k, k2))
        g3, t3, k3 = C.unpack(C.pack(g))
        self.assertTrue(np.array_equal(g, g3))
        self.assertIsNone(t3)


if __name__ == "__main__":
    unittest.main()
