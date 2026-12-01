"""Offline tests of turn_test.py's crawl and couple blocks (P2-11c) and of analyze_yard.py.

A fake game (YardRig, on test_turn's kinematic tractor-semitrailer): the throttle has a delay,
a lag and a threshold, the brake a delay, there is no creep, the truck alone accelerates more
than with the trailer, and the attach press leaves the trailer standing or connects it again
when the fifth wheel is inside a tolerance of the kingpin (the trailer then moves onto the
fifth wheel). The harness's own steps run against it on its clock; the analysis must give back
the fake's values. Nothing reaches the game.

Run: py -3 -m unittest discover -s apps/sysid -p "test_*.py" -v
"""
import contextlib
import io
import json
import math
import sys
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_yard as ay  # noqa: E402
import sysid_drive as sd  # noqa: E402
import turn_model as tm  # noqa: E402
import turn_test as tt  # noqa: E402
import yard_model as ym  # noqa: E402
from test_turn import DT, FakeSession, GameRig, configs, truck_config  # noqa: E402

TOL = {"lateral": 0.45, "gap_back": -0.4, "gap_front": 0.8, "angle_deg": 8.0}  # the fake's attach tolerance


class YardRig(GameRig):
    """GameRig with low-speed pedals (threshold, delay, lag; no creep), a brake delay and the
    attach press. The hitch sits at z_P + c = 2.026, the configured fifth wheel."""

    def __init__(self, threshold=0.12, gain=2.0, gain_alone=3.0, resist=0.15, pedal_delay=15, lag=0.3, brake_gain=6.0,
                 brake_delay=9, tol=TOL, placement_detached=False, **kw):
        kw.setdefault("c", 0.508)
        kw.setdefault("creep", (0.0, 0.0))
        super().__init__(**kw)
        self.threshold, self.gain, self.gain_alone, self.resist, self.lag = threshold, gain, gain_alone, resist, lag
        self.brake_gain, self.tol, self.placement_detached = brake_gain, tol, placement_detached
        self.thr_q = deque([0.0] * (pedal_delay + 1), maxlen=pedal_delay + 1)
        self.brk_q = deque([0.0] * (brake_delay + 1), maxlen=brake_delay + 1)
        self.drive_acc = 0.0
        self.connected, self.parked_pose, self.attaches, self.max_kmh_alone = True, None, [], 0.0

    def trailer_pose(self):
        hx, hz = tm.local_to_world(self.X, self.Z, self.psi, 0.0, self.c)
        psit = self.psi - self.g
        tx, tz = tm.local_to_world(hx, hz, psit, 0.0, -self.kingpin)
        return tx, tz, psit

    def offset(self):
        """(lateral left, gap ahead, angle) of the hitch point to the parked kingpin, in the trailer frame."""
        tx, tz, psit = self.parked_pose
        fx, fz = tm.local_to_world(self.X, self.Z, self.psi, 0.0, self.c)
        kx, kz = tm.local_to_world(tx, tz, psit, 0.0, self.kingpin)
        dx, dz = fx - kx, fz - kz
        rx, rz = tm.right_vec(psit)
        bx, bz = tm.back_vec(psit)
        return -(dx * rx + dz * rz), -(dx * bx + dz * bz), math.remainder(self.psi - psit, 2 * math.pi)

    def press(self, control):
        if control != "attach":
            return super().press(control)
        if abs(self.v) > 0.1:
            return {"accepted": True}
        if self.connected:
            self.parked_pose, self.connected = self.trailer_pose(), False
        else:
            lat, gap, ang = self.offset()
            ok = (abs(lat) <= self.tol["lateral"] and self.tol["gap_back"] <= gap <= self.tol["gap_front"]
                  and abs(math.degrees(ang)) <= self.tol["angle_deg"])
            self.attaches.append((lat, gap, math.degrees(ang), ok))
            if ok:  # the trailer keeps its heading and moves onto the fifth wheel
                self.g, self.connected = ang, True
        return {"accepted": True}

    def record(self, phase, u, gear):
        rec = super().record(phase, u, gear)
        if not self.connected:
            tx, tz, psit = self.parked_pose
            rec["x"]["trailer.0.connected"] = False
            rec["x"]["trailer.0.world.placement"] = ({"position_m": [tx, 20.0, tz], "euler_rotations": [(psit / (2 * math.pi)) % 1.0, 0, 0]}
                                                     if self.placement_detached else None)
        return rec

    def tick_game(self, phase, u, thr, brk):
        u = max(-1.0, min(1.0, u))
        self.hist.append(u)
        rec = self.record(phase, u, None)
        rec.update({"gear": self.selection if abs(self.v) > 0.05 else 0, "gear_shown": self.selection,
                    "cmd_thr": thr, "cmd_brk": brk, "armed": True, "eff_thr": self.thr_q[-1], "eff_brk": self.brk_q[-1]})
        rec["x"]["truck.brake.parking"] = self.parked
        self.rows.append(rec)
        if not self.connected:
            self.max_kmh_alone = max(self.max_kmh_alone, abs(self.v) * 3.6)
        self.thr_q.append(thr)
        self.brk_q.append(brk)
        way = 1 if self.selection > 0 else -1 if self.selection < 0 else 0
        gain = self.gain if self.connected else self.gain_alone
        target = way * gain * max(0.0, self.thr_q[0] - self.threshold) if way and not self.parked else 0.0
        self.drive_acc += (target - self.drive_acc) * min(1.0, DT / self.lag)
        stop_rate = self.resist + self.brake_gain * self.brk_q[0] + (8.0 if self.parked else 0.0)

        def dv(h):
            v = self.v + self.drive_acc * h
            v = max(0.0, v - stop_rate * h) if v > 0 else min(0.0, v + stop_rate * h) if v < 0 else 0.0
            return v - self.v
        self.advance(dv)
        if not self.connected:
            self.g = math.remainder(self.psi - self.parked_pose[2], 2 * math.pi)
        return rec


class YardSession(FakeSession):
    """FakeSession with what the crawl and couple steps use of a TurnSession."""

    def __init__(self, rig):
        super().__init__(rig)
        self.geometry = sd.Geometry(truck_config())
        self.fifth_wheel = ym.hook_of(truck_config())
        self.kingpin = ym.hook_of(ym.trailer_config(configs()))
        self.z_P = self.geometry.front + ym.L1_0
        self.detached_ok, self.parked_trailer, self.rev_goal, self.speed_ctl = False, None, None, {}

    def frame(self):
        r = self.last = self.rig.tick_game(self.phase, self.steer, self.thr, self.brk)
        problem = tm.frame_problem(r, self.phase, self.detached_ok)
        if problem:
            raise sd.Stop(problem)
        return r


def run_plan(rig, s, **plan_args):
    saved = tt.time
    tt.time = SimpleNamespace(monotonic=lambda: rig.t, time=lambda: rig.t)
    try:
        steps = tt.plan(s, **plan_args)
        with contextlib.redirect_stdout(io.StringIO()):
            for step in steps:
                step.run()
    finally:
        tt.time = saved
    return steps


# ---- the harness on the fake game -----------------------------------------------------------

class CrawlDryRun(unittest.TestCase):
    """The crawl block's steps in order against the fake, then the analysis."""

    @classmethod
    def setUpClass(cls):
        cls.rig = YardRig()
        cls.s = YardSession(cls.rig)
        cls.steps = run_plan(cls.rig, cls.s, blocks={"crawl"})
        cls.out = ay.analyze(cls.rig.rows, {"results": cls.s.results})

    def test_step_ends(self):
        reasons = {x["phase"]: x["reason"] for x in self.s.results}
        for d in ("D", "R"):
            self.assertEqual(reasons[f"crawl:{d}:pedal:0.05"], "time")
            self.assertEqual(reasons[f"crawl:{d}:pedal:0.30"], "speed cap")
            for b in ym.CRAWL_BRAKES:
                self.assertEqual(reasons[f"crawl:{d}:brake:{b:.2f}"], "stopped")
            for k in ym.CRAWL_HOLDS_KMH:
                self.assertIn(reasons[f"crawl:{d}:hold:{k:g}"], ("time", "distance"))
        self.assertEqual(self.s.gear_used.get("reverse"), "gearreverse")
        self.assertEqual(self.rig.selection, 2)  # end: back in drive
        self.assertLess(abs(self.rig.v), 0.05)

    def test_reversing_keeps_the_trailer_straight(self):
        rev = [r for r in self.rig.rows if r["phase"].startswith("crawl:R:")]
        self.assertGreater(len(rev), 1000)
        worst = max(abs(tm.hitch_angle(r)) for r in rev)
        self.assertLess(math.degrees(worst), 3.0)  # far below the 12 deg step limit
        path = sum(abs(r["speed"]) * DT for r in rev)
        self.assertGreater(path, 40.0)

    def test_analysis_finds_the_fake_pedals(self):
        for d in ("D", "R"):
            sm = self.out["pedal"]["summary"][d]
            self.assertEqual(sm["largest_not_moving"], 0.15)
            self.assertEqual(sm["smallest_moving"], 0.2)
            self.assertAlmostEqual(sm["threshold"], 0.12 + 0.15 / 2.0, delta=0.01)
            self.assertAlmostEqual(sm["gain_mps2"], 2.0, delta=0.25)
            brakes = {x["brake"]: x for x in self.out["brake"][d]}
            for b, x in brakes.items():
                self.assertTrue(x["stopped"], (d, b))
                # the throttle of the run-up still pulls for its delay and lag: a little less than brake + resistance
                self.assertAlmostEqual(x["decel_mps2"], 0.15 + 6.0 * b, delta=0.1 + 0.1 * b, msg=(d, b))
                self.assertAlmostEqual(x["v0_kmh"], 3.0, delta=0.5)
                self.assertAlmostEqual(x["model_stop_m"], x["stop_m"], delta=0.05)
            holds = {x["target_kmh"]: x for x in self.out["hold"][d]}
            self.assertEqual(sorted(holds), [1.0, 2.0, 3.0])
            for k, x in holds.items():
                self.assertIsNotNone(x["reach90_s"], (d, k))
        json.dumps(self.out)

    def test_estimate_against_the_fake(self):
        crawl = sum(st.seconds for st in self.steps if st.group == "crawl")
        frames = sum(1 for r in self.rig.rows if not r["phase"].startswith(("settle", "launch")))
        self.assertLess(abs(frames * DT - crawl) / crawl, 0.35, (frames * DT, crawl))


class CoupleDryRun(unittest.TestCase):
    """The couple block against the fake; the SDK does not report the detached trailer here."""

    placement_detached = False

    @classmethod
    def setUpClass(cls):
        cls.rig = YardRig(placement_detached=cls.placement_detached)
        cls.s = YardSession(cls.rig)
        cls.steps = run_plan(cls.rig, cls.s, blocks={"couple"})
        cls.out = ay.analyze(cls.rig.rows, {"results": cls.s.results})
        cls.attempts = {int(x["phase"].split(":")[2]): x for x in cls.s.results if x["phase"].startswith("couple:attempt:")}

    def test_outcomes_follow_the_tolerance(self):
        expected = {1: True, 2: True, 3: False, 4: True, 5: False, 6: True, 7: False, 8: True}
        self.assertEqual({i: a["connected"] for i, a in self.attempts.items()}, expected)
        for a in self.attempts.values():
            if a["connected"]:
                self.assertEqual(a["end"], "connected at the press for gap +0.60")
            else:
                self.assertEqual(a["end"], "no press connected")

    def test_presses_match_the_fake(self):
        presses = [x for x in self.s.results if x["phase"].startswith("couple:press:")]
        self.assertEqual(len(presses), len(self.rig.attaches))
        for p, (lat, gap, ang, ok) in zip(presses, self.rig.attaches):
            self.assertEqual(p["connected"], ok)
            self.assertAlmostEqual(p["lateral_m"], lat, delta=0.01)
            self.assertAlmostEqual(p["gap_m"], gap, delta=0.01)
            self.assertAlmostEqual(p["angle_deg"], ang, delta=0.05)
            self.assertAlmostEqual(p["height_m"], 0.0, delta=1e-6)
            self.assertLess(abs(p["gap_m"] - p["planned_gap_m"]), 0.12, p)  # stops near the planned gap
            self.assertEqual(p["trailer_pose_source"], "live" if self.placement_detached else "remembered")
            if ok:
                self.assertAlmostEqual(p["trailer_moved_m"], math.hypot(lat, gap), delta=0.02)
                self.assertAlmostEqual(p["joint_after"]["gap_m"], 0.0, delta=0.01)
        # the line is held: at the press the lateral offset is the planned one plus the approach angle's share
        for p in presses:
            want = p["offset_lateral_m"] + p["gap_m"] * math.tan(math.radians(p["offset_angle_deg"]))
            self.assertAlmostEqual(p["lateral_m"], want, delta=0.06, msg=p["phase"])
            self.assertAlmostEqual(p["angle_deg"], p["offset_angle_deg"], delta=1.0, msg=p["phase"])

    def test_safety(self):
        alone = [r for r in self.rig.rows if r["x"]["trailer.0.connected"] is False and r["phase"].startswith("couple:")]
        self.assertTrue(alone)
        fastest = lambda prefix: max(abs(r["speed"]) * 3.6 for r in alone if r["phase"].startswith(prefix))  # noqa: E731
        self.assertLess(fastest("couple:out"), ym.OUT_KMH + 1.5)
        self.assertLess(fastest("couple:rev"), ym.APPROACH_KMH + 1.0)
        self.assertLess(fastest("couple:near"), ym.APPROACH_KMH + 1.0)
        self.assertLess(self.rig.max_kmh_alone, ym.COUPLE_CAP_KMH - 1.0)
        gaps = [x["gap_m"] for x in self.s.results if x["phase"].startswith("couple:press:")]
        self.assertGreater(min(gaps), -ym.OVERSHOOT_M)

    def test_ends_re_attached_and_straight(self):
        self.assertTrue(self.rig.connected)
        self.assertFalse(self.s.detached_ok)
        self.assertLess(abs(math.degrees(self.rig.g)), 1.0)
        self.assertEqual(self.rig.selection, 2)
        cp = self.out["couple"]
        self.assertTrue(cp["re_attached"])
        detach = [x for x in self.s.results if x["phase"].startswith("couple:detach:")]
        self.assertEqual(len(detach), 1 + 4)  # setup + after each attempt that connected (1, 2, 4, 6)
        for d in detach:
            self.assertAlmostEqual(d["connected_joint"]["distance"], 0.0, delta=0.01)  # configured hooks meet

    def test_analysis_envelope(self):
        env = self.out["couple"]["envelope"]
        self.assertEqual(env["connected"], 5)
        self.assertLessEqual(env["connected_abs_lateral_max_m"], TOL["lateral"])
        self.assertLessEqual(env["connected_abs_angle_max_deg"], TOL["angle_deg"])
        self.assertTrue(TOL["gap_back"] <= env["connected_gap_m"][0] and env["connected_gap_m"][1] <= TOL["gap_front"])
        for a in self.out["couple"]["attempts"]:
            if a["connected"]:
                self.assertAlmostEqual(a["last_failed_gap_m"], 1.2, delta=0.12)
        for p in self.out["couple"]["presses"]:
            self.assertEqual(p["frames_connected"], p["connected"])
        self.assertIn("1 km/h", self.out["couple"]["approach"])
        breakaway = self.out["couple"]["breakaway_throttle_last"]
        self.assertGreater(breakaway["R"], 0.12)
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            ay.report(self.out)
        buffer.getvalue().encode("ascii")
        json.dumps(self.out)


class CoupleDryRunLivePlacement(CoupleDryRun):
    """The same when the SDK keeps reporting the detached trailer's placement."""

    placement_detached = True


class CoupleStops(unittest.TestCase):
    def test_trailer_that_never_attaches_stops_the_run(self):
        rig = YardRig(tol={"lateral": 0.0, "gap_back": 0.0, "gap_front": -1.0, "angle_deg": 0.0})
        s = YardSession(rig)
        with self.assertRaises(sd.Stop) as cm:
            run_plan(rig, s, blocks={"couple"}, offsets=((0.0, 0.0),))
        self.assertIn("not re-attached", str(cm.exception))
        self.assertFalse(rig.connected)

    def test_detach_that_does_not_work_stops_the_run(self):
        rig = YardRig()
        rig.press = lambda control: {"accepted": True} if control == "attach" else GameRig.press(rig, control)
        s = YardSession(rig)
        with self.assertRaises(sd.Stop) as cm:
            run_plan(rig, s, blocks={"couple"}, offsets=((0.0, 0.0),))
        self.assertIn("still connected", str(cm.exception))

    def test_retried_setup_does_not_drive_off_alone(self):
        rig = YardRig()
        s = YardSession(rig)
        steps = tt.plan(s, blocks={"couple"})
        saved = tt.time
        tt.time = SimpleNamespace(monotonic=lambda: rig.t, time=lambda: rig.t)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                steps[0].run()  # start
                steps[1].run()  # straighten, detach
                before = (rig.X, rig.Z)
                steps[1].run()  # the same step again (after a focus loss): already detached
        finally:
            tt.time = saved
        self.assertFalse(rig.connected)
        self.assertLess(math.hypot(rig.X - before[0], rig.Z - before[1]), 0.2)

    def test_disconnect_outside_the_couple_block_still_stops(self):
        r = {"v_lin": [0, 0, 0.5], "x": {"trailer.0.connected": False}}
        self.assertIn("disconnected", tm.frame_problem(r, "crawl:R:pedal:0.20"))
        self.assertIsNone(tm.frame_problem(r, "couple:rev:2", detached_ok=True))
        self.assertIn("moving forward", tm.frame_problem({"v_lin": [0, 0, -0.6], "x": {}}, "couple:near:3", True))
        self.assertIn("moving backwards", tm.frame_problem({"v_lin": [0, 0, 0.6], "x": {}}, "crawl:D:hold:2"))


# ---- the analysis on synthetic data ---------------------------------------------------------

class SyntheticCrawl(unittest.TestCase):
    """Pedal and brake steps written directly on the rig (no harness): the analysis gives back
    the threshold, gain, delay and decelerations it was made with."""

    @classmethod
    def setUpClass(cls):
        # The brake steps on a rig whose throttle acts at once, so nothing pulls while it brakes.
        rows = []
        for part, delay in (("pedal", 12), ("brake", 0)):
            rig = YardRig(threshold=0.1, gain=2.5, resist=0.1, pedal_delay=delay, lag=0.02, brake_gain=5.0, brake_delay=6)
            rig.parked = False

            def run(phase, seconds, thr, brk, until=None, rig=rig):
                t0 = rig.t
                while rig.t - t0 < seconds and not (until and until()):
                    rig.tick_game(phase, 0.0, thr, brk)

            for gear, sel in (("D", 2), ("R", -1)):
                rig.selection = sel
                if part == "pedal":
                    for thr in (0.1, 0.2, 0.3, 0.4, 0.5):
                        run(f"crawl:{gear}:rest", 1.0, 0.0, 0.5)
                        run(f"crawl:{gear}:pedal:{thr:.2f}", 12.0, thr, 0.0, until=lambda: abs(rig.v) * 3.6 >= 6.0)
                        run(f"crawl:{gear}:halt", 3.0, 0.0, 0.6)
                    continue
                for b in (0.0, 0.1, 0.3):
                    run(f"crawl:{gear}:pre:{b:.2f}", 30.0, 0.3, 0.0, until=lambda: abs(rig.v) >= 3.0 / 3.6)
                    run(f"crawl:{gear}:brake:{b:.2f}", 15.0, 0.0, b, until=lambda: abs(rig.v) < 1e-6)
                    run(f"crawl:{gear}:brake:{b:.2f}", 0.5, 0.0, b)
            if rows:  # the second rig's clock goes on after the first's
                for r in rig.rows:
                    r["sim_us"] += rows[-1]["sim_us"] + 10 ** 6
            rows += rig.rows
        cls.out = ay.analyze(rows, {"results": []})

    def test_throttle(self):
        for gear in ("D", "R"):
            sm = self.out["pedal"]["summary"][gear]
            self.assertAlmostEqual(sm["threshold"], 0.1 + 0.1 / 2.5, delta=0.005, msg=gear)
            self.assertAlmostEqual(sm["gain_mps2"], 2.5, delta=0.08, msg=gear)
            self.assertAlmostEqual(sm["delay_s"], 12 * DT + 0.02, delta=0.05, msg=gear)
            self.assertEqual(sm["largest_not_moving"], 0.1)
            steps = {x["throttle"]: x for x in self.out["pedal"]["steps"][gear]}
            self.assertEqual(steps[0.5]["reason"], None)  # no results given
            self.assertAlmostEqual(steps[0.5]["accel0"], 2.5 * 0.4 - 0.1, delta=0.03)

    def test_brakes(self):
        for gear in ("D", "R"):
            for x in self.out["brake"][gear]:
                b = x["brake"]
                self.assertAlmostEqual(x["decel_mps2"], 0.1 + 5.0 * b, delta=0.02, msg=(gear, b))
                self.assertAlmostEqual(x["delay_s"], 0.0 if b == 0 else 6 * DT, delta=0.03, msg=(gear, b))
                self.assertAlmostEqual(x["model_stop_m"], x["stop_m"], delta=0.02, msg=(gear, b))
                self.assertAlmostEqual(x["v0_kmh"], 3.0, delta=0.15)

    def test_table(self):
        self.assertIn("| quantity |", self.out["table_md"])
        self.assertIn("D: throttle threshold", self.out["table_md"])


class SyntheticHold(unittest.TestCase):
    def test_hold_metrics(self):
        rows, t = [], 0.0
        for i in range(30 * 60):  # 1 km/h target: 2 s still, ramp to 1.2 km/h, then 1.0 +- 0.1
            t = i * DT
            kmh = 0.0 if t < 2 else min(1.2, (t - 2) * 1.2) if t < 5 else 1.0 + 0.1 * math.sin(t)
            rows.append({"sim_us": int(t * 1e6), "phase": "crawl:D:hold:1", "v_lin": [0, 0, -kmh / 3.6], "pos": [kmh * t, 0, 0],
                         "rot": [0, 0, 0], "cmd_thr": 0.2, "cmd_brk": 0.0, "x": {}})
        x = ay.analyze(rows)["hold"]["D"][0]
        self.assertAlmostEqual(x["reach90_s"], 2.75, delta=0.05)
        self.assertAlmostEqual(x["overshoot_kmh"], 0.2, delta=0.01)
        self.assertLess(abs(x["mean_err_kmh"]), 0.03)
        self.assertAlmostEqual(x["std_kmh"], 0.1 / math.sqrt(2), delta=0.015)
        self.assertEqual(x["within_0.3_kmh"], 1.0)
        self.assertEqual(x["stalls"], 0)


# ---- pure functions ------------------------------------------------------------------------

class ModelTest(unittest.TestCase):
    def test_relative_pose(self):
        trailer = (100.0, 20.0, 200.0, 0.4)
        kp, fw = (0.0, 1.1, -5.066), (0.0, 1.0, 2.026)
        # truck heading = trailer + 5 deg, fifth wheel 0.3 left and 0.8 ahead of the kingpin
        ang = math.radians(5)
        kx, kz = tm.local_to_world(trailer[0], trailer[2], trailer[3], -0.3, kp[2] - 0.8)  # left = -x, ahead = -z
        h = trailer[3] + ang
        ox, oz = tm.local_to_world(kx, kz, h, 0.0, -fw[2])
        rel = ym.relative((ox, 20.05, oz, h), trailer, fw, kp)
        self.assertAlmostEqual(rel["lateral"], 0.3, places=9)
        self.assertAlmostEqual(rel["gap"], 0.8, places=9)
        self.assertAlmostEqual(rel["angle"], ang, places=12)
        self.assertAlmostEqual(rel["height"], 20.05 + 1.0 - 20.0 - 1.1, places=12)

    def test_approach_line(self):
        trailer = (0.0, 0.0, 0.0, 1.0)
        kp = (0.0, 1.0, -5.0)
        line = ym.approach_line(trailer, kp, 0.6, math.radians(10))
        rel = ym.relative((line[0], 0.0, line[1], line[2]), trailer, (0, 1.0, 0), kp)  # a truck whose origin is the fifth wheel
        self.assertAlmostEqual(rel["lateral"], 0.6, places=9)
        self.assertAlmostEqual(rel["gap"], 0.0, places=9)
        self.assertAlmostEqual(math.degrees(rel["angle"]), 10.0, places=9)
        # 3 m ahead along the line: 3 m along the truck heading, left of the line by 0
        fx, fz = line[0] - 3 * math.sin(line[2]), line[1] - 3 * math.cos(line[2])
        e, dpsi, along = ym.line_errors(line, fx, fz, line[2] + 0.1)
        self.assertAlmostEqual(e, 0.0, places=9)
        self.assertAlmostEqual(along, 3.0, places=9)
        self.assertAlmostEqual(dpsi, 0.1, places=12)
        lx, lz = tm.local_to_world(line[0], line[1], line[2], -0.5, 0.0)  # 0.5 m to the left
        self.assertAlmostEqual(ym.line_errors(line, lx, lz, line[2])[0], 0.5, places=9)

    def bicycle(self, forward, e0, psi0, metres):
        """Rear point of a kinematic bicycle (L1) following the x-axis line, steering without lag."""
        line, x, z, h = (0.0, 0.0, 0.0), -e0, 0.0, psi0
        v = 0.5 if forward else -0.5
        for _ in range(int(metres / 0.5 / 0.02)):
            e, dpsi, _ = ym.line_errors(line, x, z, h)
            delta = ym.line_steer(e, dpsi, forward) * ym.WHEEL_PER_EFF
            x -= v * math.sin(h) * 0.02
            z -= v * math.cos(h) * 0.02
            h += v * math.tan(delta) / ym.L1_0 * 0.02
        return ym.line_errors(line, x, z, h)

    def test_line_following_both_ways(self):
        # From the end of an attempt to the next line: at most 1.2 m and 20 deg apart (offsets 0.6 m, 10 deg).
        for forward in (True, False):
            for e0, psi0, metres in ((0.6, 0.0, 16), (-0.6, math.radians(10), 16), (0.6, math.radians(10), 16),
                                     (0.0, math.radians(-15), 16), (1.2, math.radians(20), 26)):
                e, dpsi, _ = self.bicycle(forward, e0, psi0, metres)
                self.assertLess(abs(e), 0.05, (forward, e0, psi0, e))
                self.assertLess(abs(math.degrees(dpsi)), 1.0, (forward, e0, psi0, dpsi))

    def test_reverse_trailer_steer_holds_the_hitch(self):
        c, L2, L1 = ym.HITCH_C, ym.TRAILER_L2, ym.L1_0
        for g0, err0 in ((math.radians(5), 0.0), (math.radians(-3), math.radians(4))):
            g, psit, v, ds = g0, err0, -0.8, 0.02
            for _ in range(int(40 / 0.8 / ds)):
                delta = ym.reverse_trailer_steer(g, psit) * ym.WHEEL_PER_EFF
                r = v * math.tan(delta) / L1
                gdot = tm.gamma_rate(g, r, v, c, L2)
                psit += (r - gdot) * ds
                g += gdot * ds
            self.assertLess(abs(math.degrees(g)), 0.3, g0)
            self.assertLess(abs(math.degrees(psit)), 0.5, err0)
        self.assertGreater(ym.reverse_trailer_steer(0.1, 0.0), 0)  # steer toward the hitch angle when reversing

    def test_crawl_speed(self):
        ctl = ym.CrawlSpeed()
        thr, brk = ctl.update(0.0, 0.5, 0.1)
        self.assertEqual((thr, brk), (0.08, 0.0))
        for _ in range(19):  # standing: the ramp rises 0.05 per second
            thr, _ = ctl.update(0.0, 0.5, 0.1)
        self.assertAlmostEqual(thr, 0.08 + 19 * 0.005)
        thr, _ = ctl.update(0.2, 0.5, 0.1)  # moving: the ramp less what it rose in the response time
        self.assertAlmostEqual(ctl.breakaway, 0.175 - 0.05 * 0.6)
        self.assertAlmostEqual(thr, 0.175 + 0.1 * 0.1)  # the PI wants more; the throttle rises at 0.1/s
        thr, _ = ctl.update(0.5, 0.5, 0.1)
        self.assertAlmostEqual(thr, 0.85 * 0.145 + 0.25 * 0.0 + 0.1 * 0.3 * 0.1)  # on target: about 0.85 x breakaway
        thr, brk = ctl.update(1.0, 0.3, 0.1)  # far too fast: brake
        self.assertEqual((thr, brk), (0.0, 0.3))
        self.assertEqual(ctl.update(0.42, 0.3, 0.1)[1], 0.0)  # 0.12 m/s too fast: only less throttle
        ctl.reset()
        self.assertAlmostEqual(ctl.update(0.0, 0.3, 0.1)[0], 0.9 * 0.145)  # restart near the last breakaway
        self.assertEqual(ctl.update(0.0, 0.0, 0.1), (0.0, 0.5))

    def test_stop_rules(self):
        self.assertEqual(ym.pedal_stop(6.0 / 3.6, 1.0, 1.0, 0.0, False), "speed cap")
        self.assertEqual(ym.pedal_stop(0.5, 1.0, 1.0, math.radians(12), True), "hitch limit")
        self.assertIsNone(ym.pedal_stop(0.5, 1.0, 1.0, math.radians(12), False))
        self.assertEqual(ym.pedal_stop(0.5, 15.0, 1.0, 0.0, False), "distance")
        self.assertEqual(ym.pedal_stop(0.0, 0.0, 12.0, 0.0, False), "time")
        state = {}
        self.assertIsNone(ym.pre_stop(3.0 / 3.6, 1.0, 0.0, False, state))
        self.assertEqual(ym.pre_stop(3.2 / 3.6, 2.6, 0.0, False, state), "steady")
        self.assertIsNone(ym.pre_stop(2.0 / 3.6, 2.7, 0.0, False, state))
        state = {}
        self.assertIsNone(ym.brake_stop(0.01, 1.0, state))
        self.assertEqual(ym.brake_stop(0.01, 1.5, state), "stopped")
        self.assertEqual(ym.brake_stop(0.5, 12.0, {}), "time")
        self.assertEqual(ym.parse_offsets("0:0, 0.3:5,-0.6"), ((0.0, 0.0), (0.3, 5.0), (-0.6, 0.0)))
        self.assertEqual(ym.hook_of(truck_config()), (0.0, 1.0, 2.026))
        self.assertEqual(ym.hook_of(ym.trailer_config(configs())), (0.0, 1.0, -5.066))


class PlanTest(unittest.TestCase):
    def test_default_blocks_unchanged(self):
        self.assertEqual(tt.BLOCKS, ("creep", "turns", "max", "scurve", "reverse"))
        self.assertFalse(any(s.group in ("crawl", "couple") for s in tt.plan(None)))

    def test_yard_blocks(self):
        steps = tt.plan(None, blocks={"crawl", "couple"})
        groups = [s.group for s in steps]
        self.assertEqual(groups[0], "start")
        self.assertEqual(groups[-1], "end")
        self.assertEqual(groups.count("crawl"), 2 * (5 + 3 + 4))
        self.assertEqual(groups.count("couple"), 1 + 7 + 1)
        self.assertLess(groups.index("crawl"), groups.index("couple"))
        self.assertTrue(steps[-2].label.startswith("couple: re-attach"))
        minutes = sum(s.seconds for s in steps) / 60
        self.assertTrue(15 < minutes < 25, minutes)
        only = tt.plan(None, blocks={"couple"}, offsets=((0.3, 5.0),), gaps=(1.0, 0.0))
        self.assertEqual([s.group for s in only], ["start", "couple", "couple", "couple", "end"])
        self.assertIn("lateral +0.30 m, angle +5 deg, attach at gaps +1.00, +0.00 m", only[2].label)


if __name__ == "__main__":
    unittest.main()
