"""Offline tests of turn_test.py's step list and stop rules and of analyze_turn.py on synthetic
runs: a kinematic tractor-semitrailer with the game's conventions (SDK placements in turns,
z backwards, the hitch at c behind the truck's no-slip point), a first-order steering plant
with a delay and a limit, driven through the harness's phase names and stop rules. The
analysis must give back the parameters the run was made with. Nothing reaches the game.

Run: py -3 -m unittest discover -s apps/sysid -p "test_turn.py" -v
"""
import contextlib
import io
import json
import math
import random
import sys
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
import turn_model as tm  # noqa: E402
import analyze_turn as at  # noqa: E402
import sysid_drive as sd  # noqa: E402
import turn_test as tt  # noqa: E402

DT = 1 / 60
SUB = 5  # integration steps per frame


def truck_config(z_front=-1.640, z_drive=1.518, z_tag=2.813, hook=2.026):
    """The Scania S 6x2's SDK truck configuration (hook as configured, not where the sim joins)."""
    attrs = [{"name": "hook.position", "index": None, "value": [0.0, 1.0, hook]}]
    wheels = [(-1.0, z_front, True, False), (1.0, z_front, True, False), (-0.9, z_drive, False, False),
              (0.9, z_drive, False, False), (-0.9, z_tag, False, True), (0.9, z_tag, False, True)]
    for i, (x, z, steer, lift) in enumerate(wheels):
        attrs += [{"name": "wheel.position", "index": i, "value": [x, 0.5, z]},
                  {"name": "wheel.steerable", "index": i, "value": steer},
                  {"name": "wheel.liftable", "index": i, "value": lift}]
    return {"attributes": attrs}


def configs(kingpin=-5.066):
    attrs = [{"name": "id", "index": None, "value": "vehicle.scs.box"},
             {"name": "hook.position", "index": None, "value": [0.0, 1.0, kingpin]}]
    for i, z in enumerate((1.5416, 1.5416, 2.8574, 2.8574, 4.1614, 4.1614)):
        attrs += [{"name": "wheel.position", "index": i, "value": [0.82 * (-1) ** (i + 1), 0.512, z]},
                  {"name": "wheel.liftable", "index": i, "value": i < 2}]
    return {"trailer.0": {"attributes": attrs}, "controls": {"attributes": [{"name": "shifter.type", "value": "automatic"}]}}


class Rig:
    """Kinematic tractor-semitrailer. State: the truck's no-slip point P (world x, z), heading,
    hitch angle, applied steering, speed."""

    def __init__(self, L1_0=3.158, L1_k=-0.4, c=0.478, L2=7.851, z_P=1.518, kingpin=-5.066, a=0.6, delay=3,
                 limit=0.94, joint_deg=85.0, creep=(0.9, -0.7), noise_pos=0.0, noise_rot=0.0, seed=3):
        self.L1_0, self.L1_k, self.c, self.L2, self.z_P, self.kingpin = L1_0, L1_k, c, L2, z_P, kingpin
        self.a, self.delay, self.limit, self.joint = a, delay, limit, math.radians(joint_deg)
        self.creep = creep
        self.noise_pos, self.noise_rot, self.rng = noise_pos, noise_rot, random.Random(seed)
        self.X, self.Z, self.psi, self.g = -26000.0, -46000.0, 0.3, 0.0
        self.eff = self.v = self.t = 0.0
        self.frame = 0
        self.hist = deque([0.0] * (delay + 1), maxlen=delay + 1)
        self.rows = []

    def c_s(self, v):
        return 0.2 + 0.05 * abs(v)

    def L1(self, d):
        return self.L1_0 + self.L1_k * d * d

    def yaw(self):
        d = tm.WHEEL_PER_EFF * self.eff
        return self.v * math.tan(d) / self.L1(d)

    def record(self, phase, u, gear):
        d = tm.WHEEL_PER_EFF * self.eff
        L, r = self.L1(d), self.yaw()
        if abs(d) < 1e-9:
            left = right = d
        else:  # an Ackermann pair (track 2 m) whose bicycle angle is d
            cot = 1 / math.tan(abs(d))
            inner, outer = math.atan(1 / (cot - 1.0 / L)), math.atan(1 / (cot + 1.0 / L))
            left, right = (inner, outer) if d > 0 else (-outer, -inner)
        ox, oz = tm.local_to_world(self.X, self.Z, self.psi, 0.0, -self.z_P)
        hx, hz = tm.local_to_world(self.X, self.Z, self.psi, 0.0, self.c)
        psit = self.psi - self.g
        tx, tz = tm.local_to_world(hx, hz, psit, 0.0, -self.kingpin)
        n = lambda s: self.rng.gauss(0.0, s) if s else 0.0  # noqa: E731
        shown = gear if gear else 2
        return {"t": self.t, "sim_us": int(round(self.t * 1e6)), "frame": self.frame, "phase": phase, "cmd_steer": u,
                "eff_steer": self.eff, "w0": left / (2 * math.pi), "w1": right / (2 * math.pi), "speed": self.v,
                "gear": gear if abs(self.v) > 0.05 else 0, "gear_shown": shown, "v_lin": [-r * self.z_P, 0.0, -self.v],
                "v_ang": [0.0, r / (2 * math.pi), 0.0], "pos": [ox + n(self.noise_pos), 20.0, oz + n(self.noise_pos)],
                "rot": [(self.psi / (2 * math.pi)) % 1.0 + n(self.noise_rot), 0.0, 0.0], "paused": False, "focus": True,
                "attempt": 0,
                "x": {"trailer.0.connected": True,
                      "trailer.0.world.placement": {"position_m": [tx + n(self.noise_pos), 20.0, tz + n(self.noise_pos)],
                                                    "euler_rotations": [(psit / (2 * math.pi)) % 1.0 + n(self.noise_rot), 0.0, 0.0]},
                      "truck.wheel.on_ground[4]": False, "truck.wheel.on_ground[5]": False}}

    def tick(self, phase, u, v_target, gear, tau=1.0):
        u = max(-1.0, min(1.0, u))
        self.hist.append(u)
        self.rows.append(self.record(phase, u, gear))
        self.advance(lambda h: (v_target - self.v) * h / tau)
        return self.rows[-1]

    def advance(self, dv):
        applied = self.hist[0]  # the command `delay` frames ago
        h = DT / SUB
        for _ in range(SUB):
            self.v += dv(h)
            self.eff = max(-self.limit, min(self.limit, self.eff + h * (self.a * applied - self.c_s(self.v) * self.eff)))
            r = self.yaw()
            g = self.g + h * tm.gamma_rate(self.g, r, self.v, self.c, self.L2)
            self.g = max(-self.joint, min(self.joint, g))  # the trailer meets the cab
            self.X -= self.v * math.sin(self.psi) * h
            self.Z -= self.v * math.cos(self.psi) * h
            self.psi += r * h
        self.t += DT
        self.frame += 1


class GameRig(Rig):
    """The rig driven like the game: pedals, the gear selection and the parking brake, changed by
    the core presses as measured for the automatic gearbox (gearreverse -> R, gearup R -> N -> D;
    reverse and drive do nothing). Standing, the engine gear is 0 and the selection shows in the
    displayed gear."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.selection, self.parked = 2, True

    def press(self, control):
        if control == "parkingbrake":
            self.parked = not self.parked
        elif control == "gearreverse":
            self.selection = -1
        elif control == "gearup":
            self.selection = {-1: 0, 0: 2}.get(self.selection, self.selection)
        return {"accepted": True}

    def tick_game(self, phase, u, thr, brk):
        u = max(-1.0, min(1.0, u))
        self.hist.append(u)
        rec = self.record(phase, u, None)
        rec.update({"gear": self.selection if abs(self.v) > 0.05 else 0, "gear_shown": self.selection,
                    "cmd_thr": thr, "cmd_brk": brk, "armed": True})
        rec["x"]["truck.brake.parking"] = self.parked
        self.rows.append(rec)
        way = 1 if self.selection > 0 else -1 if self.selection < 0 else 0

        def dv(h):
            a = 0.0
            if way and not self.parked:
                a = way * 2.0 * thr
                if thr == 0 and brk == 0:
                    a += ((self.creep[0] if way > 0 else self.creep[1]) - self.v) / 1.5
            v = self.v + a * h
            stop = (6.0 * brk + (8.0 if self.parked else 0.0)) * h
            v = max(0.0, v - stop) if v > 0 else min(0.0, v + stop)
            return v - self.v
        self.advance(dv)
        return rec


class FakeSession:
    """What turn_test's steps use of a TurnSession, on a GameRig, on the rig's clock."""
    pedals = sd.Session.pedals
    hold = sd.Session.hold
    ensure_room = tt.TurnSession.ensure_room

    def __init__(self, rig):
        self.rig = rig
        self.phase, self.goal, self.last = "init", 0.0, None
        self.steer = self.thr = self.brk = 0.0
        self.vi, self.vi_us, self.epoch, self.lease = 0.0, None, 1, "fake"
        self.shifter = self.saved_shifter = None
        self.shifter_kind = "automatic"
        self.press_override, self.presses, self.results, self.gear_used, self.moving_gear = {}, [], [], {}, {}
        self.trailer, self.start_state = tm.TrailerGeometry(configs()), {}
        self.client = SimpleNamespace(request=self.request)

    def request(self, command, **kw):
        assert command == "drive" and kw["action"] == "press" and kw["epoch"] == self.epoch, kw
        return self.rig.press(kw["control"])

    def send(self, steer=None, thr=None, brk=None):
        if steer is not None:
            self.steer = max(-1.0, min(1.0, steer))
        if thr is not None:
            self.thr = max(0.0, min(1.0, thr))
        if brk is not None:
            self.brk = max(0.0, min(1.0, brk))

    def frame(self):
        r = self.last = self.rig.tick_game(self.phase, self.steer, self.thr, self.brk)
        problem = tm.frame_problem(r, self.phase)
        if problem:
            raise sd.Stop(problem)
        return r

    def drive(self, seconds, v_target, steer_fn, phase):
        self.phase = phase
        end = self.rig.t + seconds
        r, t0 = self.frame(), self.rig.t
        while self.rig.t < end:
            thr, brk = self.pedals(r, v_target) if v_target is not None else (self.thr, self.brk)
            self.send(steer_fn(r, self.rig.t - t0), thr, brk)
            r = self.frame()
        return r


def drive(rig, phase, steer, v_target, stop, gear=1, tau=1.0, longest=200.0):
    """Like turn_test.measure: steer(prev_record, t), stop(record, p)."""
    start, dist = rig.t, 0.0
    window = deque()
    p = SimpleNamespace(elapsed=0.0, dist=0.0, hitch=0.0, steady=[], plateau=[])
    while True:
        prev = rig.rows[-1] if rig.rows else {"eff_steer": 0.0}
        rec = rig.tick(phase, steer(prev, rig.t - start), v_target, gear, tau)
        dist += abs(rig.v) * DT
        p.elapsed, p.dist, p.hitch = rig.t - start, dist, tm.hitch_angle(rec)
        window.append((p.elapsed, p.hitch, rec["eff_steer"], dist))
        while window[0][0] < p.elapsed - max(tm.STEADY_WINDOW_S, tm.PLATEAU_S):
            window.popleft()
        p.steady = [(t, h, e) for t, h, e, _ in window if t >= p.elapsed - tm.STEADY_WINDOW_S]
        p.plateau = [(t, abs(h), d) for t, h, _, d in window if t >= p.elapsed - tm.PLATEAU_S]
        if stop(rec, p) or p.elapsed > longest:
            return rec


def to(target):
    return lambda prev, t: 8.0 * (target - prev["eff_steer"])


def straighten(rig, min_m=25.0, kmh=10.0):
    drive(rig, "straighten", to(0.0), kmh / 3.6,
          lambda r, p: p.dist >= min_m and abs(p.hitch) < tt.STRAIGHT_DEG * tm.DEG and abs(r["eff_steer"]) < 0.03)


def stand(rig, phase, seconds=1.5, gear=1):
    drive(rig, phase, to(0.0), 0.0, lambda r, p: p.elapsed >= seconds and abs(rig.v) < 0.05, gear=gear, tau=0.5)


def scenario(rig, turns, scurves=tt.SCURVES, rev_straights=2, rev_effs=(0.1, -0.2)):
    stand(rig, "settle", 1.0)
    straighten(rig)
    stand(rig, "creep_hold:D")
    drive(rig, "creep:D", to(0.0), rig.creep[0], lambda r, p: p.elapsed >= tt.CREEP_S, tau=1.5)
    stand(rig, "creep_stop:D")
    for eff, kmh in turns:
        straighten(rig)
        drive(rig, f"settle:{kmh}:{eff:+.2f}", to(0.0), kmh / 3.6, lambda r, p: p.elapsed >= 3.0)
        steer = (lambda prev, t: math.copysign(1.0, eff)) if abs(eff) >= 1 else to(eff)
        drive(rig, f"turn:{kmh}:{eff:+.2f}", steer, kmh / 3.6, lambda r, p: tm.turn_stop(p.steady, p.dist, p.elapsed, p.hitch))
    straighten(rig)
    drive(rig, "max_artic:+1", lambda prev, t: 1.0, tt.MAX_ARTIC_KMH / 3.6,
          lambda r, p: tm.max_artic_stop(p.plateau, p.dist, p.elapsed, p.hitch))
    stand(rig, "max_artic_stop")
    straighten(rig, 30.0, 5.0)
    for kmh, size, amp in scurves:
        straighten(rig)
        state = {"sign": 1.0, "flips": 0, "since": 0.0}

        def steer(prev, t, size=size, amp=amp, state=state):
            if state["flips"] < 6 and (state["sign"] * prev["eff_steer"] >= amp or t - state["since"] > 4.0):
                state["sign"], state["flips"], state["since"] = -state["sign"], state["flips"] + 1, t
            return state["sign"] * size
        drive(rig, f"scurve:{kmh}:{size:.1f}:{amp:.2f}", steer, kmh / 3.6, lambda r, p, st=state: st["flips"] >= 6)
        drive(rig, f"scurve_release:{kmh}:{size:.1f}", lambda prev, t: 0.0, kmh / 3.6, lambda r, p: p.elapsed >= 2.5)
    straighten(rig, 20.0)
    stand(rig, "gear:reverse:stop")
    stand(rig, "creep_hold:R", gear=-1)
    drive(rig, "creep:R", to(0.0), rig.creep[1],
          lambda r, p: p.elapsed >= tt.CREEP_S or abs(p.hitch) >= tm.REV_STRAIGHT_LIMIT_DEG * tm.DEG, gear=-1, tau=1.5)
    stand(rig, "creep_stop:R", gear=-1)
    for i in range(rev_straights):
        straighten(rig, 20.0)
        stand(rig, "gear:reverse:stop")
        drive(rig, f"rev_straight:{i}", to(0.0), -tt.REV_KMH / 3.6,
              lambda r, p: tm.rev_stop(p.hitch, p.dist, p.elapsed, tm.REV_STRAIGHT_LIMIT_DEG, tm.REV_STRAIGHT_MAX_M), gear=-1)
        stand(rig, f"rev_brake:{i}", gear=-1)
    for e in rev_effs:
        straighten(rig, 20.0)
        stand(rig, "gear:reverse:stop")
        drive(rig, f"rev_lead:{e:+.2f}", to(0.0), -tt.REV_KMH / 3.6, lambda r, p: p.elapsed >= 2.5 and p.dist >= 1.5, gear=-1)
        drive(rig, f"rev_step:{e:+.2f}", to(e), -tt.REV_KMH / 3.6,
              lambda r, p: tm.rev_stop(p.hitch, p.dist, p.elapsed, tm.REV_STEP_LIMIT_DEG, tm.REV_STEP_MAX_M), gear=-1)
        stand(rig, f"rev_brake:{e:+.2f}", gear=-1)
    return rig.rows


TURNS = [(0.25, 5), (0.25, 10), (0.25, 15), (0.35, 5), (0.5, 10), (0.5, 15), (-0.25, 10), (0.75, 5), (1.0, 5)]


class SyntheticRun(unittest.TestCase):
    """The analysis on a clean synthetic run gives back the run's parameters."""

    rig_args = {}
    tol = 1.0  # tolerance multiplier

    @classmethod
    def setUpClass(cls):
        cls.rig = Rig(**cls.rig_args)
        rows = scenario(cls.rig, TURNS)
        cls.out = at.analyze(rows, truck_config(), configs(), {"results": []})

    def near(self, value, expected, tol, what):
        self.assertIsNotNone(value, what)
        self.assertLessEqual(abs(value - expected), tol * self.tol, f"{what}: {value} vs {expected}")

    def test_coupling_point(self):
        cp = self.out["coupling"]
        self.near(cp["fifth_wheel_z"], self.rig.z_P + self.rig.c, 0.01, "fifth wheel z")
        self.near(cp["kingpin_z"], self.rig.kingpin, 0.01, "kingpin z")
        self.near(cp["fifth_wheel_x"], 0.0, 0.01, "fifth wheel x")
        self.assertLess(cp["rms_m"], 0.01 * self.tol)
        self.assertEqual(cp["config_fifth_wheel_z"], 2.026)

    def test_truck_wheelbase(self):
        fit = self.out["L1_fit"]
        self.near(fit["L1_0"], self.rig.L1_0, 0.01, "L1_0")
        self.near(fit["k_per_rad2"], self.rig.L1_k, 0.08, "L1 k")
        self.near(self.out["direct"]["z_P"], self.rig.z_P, 0.02, "z_P")

    def test_trailer_parameters(self):
        c, L2 = self.rig.c, self.rig.L2
        self.near(self.out["direct"]["c"], c, 0.03, "direct c")
        self.near(self.out["direct"]["L2"], L2, 0.03, "direct L2")
        tf = self.out["transient_fit"]
        self.near(tf["c"], c, 0.03, "transient c")
        self.near(tf["L2"], L2, 0.03, "transient L2")
        self.assertEqual(self.out["model"]["source"], "transient (forward)")
        sf = self.out["steady_fit"]
        self.near(sf["L2"], L2, 0.1, "steady L2")
        self.near(sf["c"], c, 0.15, "steady c")
        self.near(sf["L2_with_direct_c"], L2, 0.05, "steady L2 with direct c")
        for key in ("forward", "reverse"):
            reg = self.out["rate_regression"][key]
            self.near(reg["L2"], L2, 0.1, f"{key} rate regression L2")
            self.near(reg["c"], c, 0.1, f"{key} rate regression c")

    def test_steady_turns_against_model(self):
        settled = [x for x in self.out["turns"] if x["hitch_settled_deg"] is not None]
        self.assertEqual(len(settled), 7)
        for x in settled:
            truth = math.degrees(tm.steady_hitch(x["kappa"], self.rig.c, self.rig.L2))
            self.near(x["hitch_settled_deg"], truth, 0.15, f"settled hitch {x['phase']}")
            self.near(x["hitch_model_deg"], truth, 0.15, f"model hitch {x['phase']}")
        limit = [x for x in self.out["turns"] if x["phase"] in ("turn:5:+0.75", "turn:5:+1.00")]
        for x in limit:  # too tight for a steady trailer: the turn ends at the hitch limit
            self.assertFalse(x["steady"], x["phase"])
            self.assertTrue(x["at_limit"], x["phase"])
            self.assertIsNone(x["hitch_model_deg"], x["phase"])

    def test_reversing(self):
        rf = self.out["reverse_fit"]
        self.near(rf["L2"], self.rig.L2, 0.05, "reverse L2")
        growth = [x for x in self.out["reverse_straight"] if x.get("growth_L_m")]
        self.assertEqual(len(growth), 2)
        for x in growth:
            self.near(x["growth_L_m"], self.rig.L2, 0.15, "hitch growth length")
            self.assertLess(x["model_rms_deg"], 0.3 * self.tol)
        for x in self.out["reverse_steps"]:
            self.assertIsNotNone(x["t20_s"], x["phase"])
            self.near(x["model_t20_s"], x["t20_s"], 0.2, f"time to 20 deg {x['phase']}")
            self.near(x["L1_reverse"], self.rig.L1(x["delta"]), 0.03, f"reverse L1 {x['phase']}")

    def test_steering(self):
        st = self.out["steering"]
        for band, kmh in (("5 km/h", 5), ("10 km/h", 10), ("15 km/h", 15)):
            plant = st["plant"][band]
            self.assertEqual(plant["delay_frames"], self.rig.delay, band)
            self.near(plant["a"], self.rig.a, 0.03, f"a {band}")
            self.near(plant["c"], self.rig.c_s(kmh / 3.6), 0.04, f"c {band}")
        self.near(st["reversal_delay_frames"], self.rig.delay, 0.6, "reversal delay")
        self.near(st["max_abs_eff"], self.rig.limit, 0.002, "steering limit")
        self.assertTrue(any(abs(x["eff"]) > 0.93 for x in st["full_command"]))
        # Turning back from -amp the centring adds c*|eff| to a: at most a + c(10 km/h) * 0.6.
        self.assertGreater(st["max_rate_eff_per_s"], self.rig.a - 0.02 * self.tol)
        self.assertLess(st["max_rate_eff_per_s"], self.rig.a + self.rig.c_s(10 / 3.6) * 0.6 + 0.02 * self.tol)

    def test_creep_and_articulation(self):
        cr = self.out["creep"]
        self.near(cr["creep:D"]["plateau_kmh"], self.rig.creep[0] * 3.6, 0.05, "creep D")
        self.near(cr["creep:R"]["plateau_kmh"], self.rig.creep[1] * 3.6, 0.05, "creep R")
        art = self.out["articulation"]["max_artic:+1"]
        self.near(art["max_deg"], math.degrees(self.rig.joint), 0.1, "largest articulation")

    def test_report_prints_in_a_korean_console(self):
        self.assertIn("| quantity |", self.out["table_md"])
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            at.report(self.out)
        buffer.getvalue().encode("ascii")  # cp949 consoles print ASCII
        json.dumps(self.out)


class HarnessDryRun(unittest.TestCase):
    """turn_test's own steps (a shortened plan) run in order against the GameRig on its clock:
    parking brake, gear presses, straightening, the stop rules, then the analysis of what they
    logged."""

    @classmethod
    def setUpClass(cls):
        cls.rig = GameRig()
        cls.s = FakeSession(cls.rig)
        saved = tt.time
        tt.time = SimpleNamespace(monotonic=lambda: cls.rig.t, time=lambda: cls.rig.t)
        try:
            cls.steps = tt.plan(cls.s, positions=(0.25, 1.0), speeds=(5, 10), mirror=((0.25, 10),), rev_straights=1,
                                rev_effs=(0.2,))
            buffer = io.StringIO()
            with contextlib.redirect_stdout(buffer):
                for step in cls.steps:
                    step.run()
        finally:
            tt.time = saved
        cls.out = at.analyze(cls.rig.rows, truck_config(), configs(),
                             {"results": cls.s.results, "gear_used": cls.s.gear_used, "moving_engine_gear": cls.s.moving_gear})

    def test_gears_and_parking_brake(self):
        controls = [p["control"] for p in self.s.presses]
        self.assertEqual(controls[0], "parkingbrake")
        self.assertEqual(controls.count("parkingbrake"), 1)
        self.assertEqual(self.s.gear_used, {"reverse": "gearreverse", "drive": "gearup,gearup"})
        self.assertEqual(self.s.moving_gear, {"drive": 2, "reverse": -1})
        self.assertEqual(self.rig.selection, 2)  # left in drive
        self.assertLess(abs(self.rig.v), 0.05)

    def test_step_ends(self):
        reasons = {x["phase"]: x["reason"] for x in self.s.results}
        self.assertEqual(reasons["turn:5:+0.25"], "steady")
        self.assertEqual(reasons["turn:10:-0.25"], "steady")
        self.assertEqual(reasons["turn:5:+1.00"], "hitch limit")
        self.assertEqual(reasons["max_artic:+1"], "plateau")
        self.assertEqual(reasons["creep:D"], "time")
        self.assertEqual(reasons["creep:R"], "time")
        self.assertIn(reasons["rev_straight:0"], ("hitch limit", "distance"))
        self.assertEqual(reasons["rev_step:+0.20"], "hitch limit")
        self.assertEqual(reasons["scurve:5:0.3:0.20"], "done")
        peak = {x["phase"]: x["hitch_peak_deg"] for x in self.s.results}
        self.assertLess(peak["rev_step:+0.20"], 30.0)  # braked before 30 deg

    def test_analysis_of_the_harness_run(self):
        model = self.out["model"]
        self.assertLess(abs(model["L2"] - self.rig.L2), 0.05)
        self.assertLess(abs(model["c"] - self.rig.c), 0.05)
        self.assertLess(abs(self.out["coupling"]["fifth_wheel_z"] - (self.rig.z_P + self.rig.c)), 0.01)
        self.assertAlmostEqual(self.out["creep"]["creep:D"]["plateau_kmh"], self.rig.creep[0] * 3.6, delta=0.1)
        self.assertAlmostEqual(self.out["creep"]["creep:R"]["plateau_kmh"], self.rig.creep[1] * 3.6, delta=0.1)
        self.assertEqual(self.out["steering"]["plant"]["5 km/h"]["delay_frames"], self.rig.delay)
        self.assertEqual(self.out["moving_engine_gear"], {"drive": 2, "reverse": -1})


class NoisySyntheticRun(SyntheticRun):
    """The same with 2 mm position noise and 1e-5 turn heading noise on every logged placement."""

    rig_args = {"noise_pos": 0.002, "noise_rot": 1e-5, "seed": 11}
    tol = 2.5


class ModelTest(unittest.TestCase):
    def test_forward_settles_at_the_steady_angle(self):
        kappa, c, L2, v = 1 / 15.0, 0.478, 7.851, 2.0
        t = [i * 0.05 for i in range(2400)]
        g = tm.simulate_hitch(t, [v] * len(t), [v * kappa] * len(t), 0.0, c, L2)
        self.assertAlmostEqual(g[-1], tm.steady_hitch(kappa, c, L2), places=4)
        self.assertIsNone(tm.steady_hitch(1 / 7.0, c, L2))  # tighter than sqrt(L2^2 - c^2)
        self.assertAlmostEqual(tm.steady_hitch(-kappa, c, L2), -tm.steady_hitch(kappa, c, L2))

    def test_reversing_grows_by_e_per_L2(self):
        L2, v = 7.851, -0.8
        t = [i * 0.02 for i in range(3000)]
        g = tm.simulate_hitch(t, [v] * len(t), [0.0] * len(t), math.radians(0.5), 0.478, L2)
        s = abs(v) * t[-1]
        self.assertAlmostEqual(math.log(math.tan(g[-1] / 2) / math.tan(math.radians(0.25))), s / L2, places=3)

    def test_equivalent_angle_of_an_ackermann_pair(self):
        d, L = 0.4, 3.158
        cot = 1 / math.tan(d)
        inner, outer = math.atan(1 / (cot - 1 / L)), math.atan(1 / (cot + 1 / L))
        self.assertAlmostEqual(tm.equivalent_angle(inner, outer), d, places=9)
        self.assertAlmostEqual(tm.equivalent_angle(-outer, -inner), -d, places=9)
        self.assertEqual(tm.equivalent_angle(0.0, 0.0), 0.0)

    def test_hitch_angle_sign_and_wrap(self):
        r = {"rot": [0.01, 0, 0], "x": {"trailer.0.connected": True,
                                        "trailer.0.world.placement": {"euler_rotations": [0.99, 0, 0], "position_m": [0, 0, 0]}}}
        self.assertAlmostEqual(tm.hitch_angle(r), 0.02 * 2 * math.pi)  # truck turned left of the trailer, across the wrap
        r["x"]["trailer.0.connected"] = False
        self.assertIsNone(tm.hitch_angle(r))


class StopRuleTest(unittest.TestCase):
    def window(self, span_deg, seconds=3.0, eff_span=0.0):
        n = int(seconds * 60)
        return [(i / 60, math.radians(30 + span_deg * i / n), 0.25 + eff_span * i / n) for i in range(n + 1)]

    def test_steady(self):
        self.assertTrue(tm.is_steady(self.window(0.1)))
        self.assertFalse(tm.is_steady(self.window(0.2)))
        self.assertFalse(tm.is_steady(self.window(0.1, eff_span=0.05)))
        self.assertFalse(tm.is_steady(self.window(0.0, seconds=2.0)))

    def test_turn_stop(self):
        w = self.window(0.1)
        self.assertIsNone(tm.turn_stop(w, 10.0, 8.0, math.radians(30)))  # steady but too short
        self.assertEqual(tm.turn_stop(w, 30.0, 20.0, math.radians(30)), "steady")
        self.assertEqual(tm.turn_stop(self.window(2.0), 30.0, 20.0, math.radians(80)), "hitch limit")
        self.assertEqual(tm.turn_stop(self.window(2.0), 131.0, 50.0, 0.5), "distance")
        self.assertEqual(tm.turn_stop(self.window(2.0), 60.0, 111.0, 0.5), "time")

    def test_max_articulation_stop(self):
        flat = [(i / 60, math.radians(78.0), i / 60 * 0.7) for i in range(241)]
        rising = [(i / 60, math.radians(60 + i / 60), i / 60 * 0.7) for i in range(241)]
        stuck = [(i / 60, math.radians(78.0), 0.2) for i in range(241)]
        self.assertEqual(tm.max_artic_stop(flat, 20.0, 30.0, math.radians(78)), "plateau")
        self.assertIsNone(tm.max_artic_stop(rising, 20.0, 30.0, math.radians(64)))
        self.assertIsNone(tm.max_artic_stop(stuck, 20.0, 30.0, math.radians(78)))  # not moving: not a plateau yet
        self.assertEqual(tm.max_artic_stop(rising, 20.0, 30.0, math.radians(100)), "hitch limit")

    def test_rev_stop(self):
        self.assertIsNone(tm.rev_stop(math.radians(14.9), 49.0, 65.0, 15.0, 50.0))
        self.assertEqual(tm.rev_stop(math.radians(-15.0), 10.0, 5.0, 15.0, 50.0), "hitch limit")
        self.assertEqual(tm.rev_stop(0.0, 50.0, 5.0, 15.0, 50.0), "distance")
        self.assertEqual(tm.rev_stop(0.0, 5.0, 70.0, 15.0, 50.0), "time")
        self.assertGreater(tm.REV_MAX_S * tt.REV_KMH / 3.6, tm.REV_STRAIGHT_MAX_M)  # time never cuts the 50 m short

    def frame(self, v=1.0, hitch_deg=0.0, connected=True, gear=None):
        return {"v_lin": [0, 0, -v], "hitch": math.radians(hitch_deg), "gear": gear, "x": {"trailer.0.connected": connected}}

    def test_frame_problem(self):
        fp = tm.frame_problem
        self.assertIsNone(fp(self.frame(30.0, 120.0, False), "init"))
        self.assertIsNone(fp(self.frame(30.0, 120.0, False), "stop"))
        self.assertIsNone(fp(self.frame(4.0, 60.0, gear=2), "turn:15:+0.50"))
        self.assertIn("disconnected", fp(self.frame(connected=False), "turn:5:+0.25"))
        self.assertIn("cap", fp(self.frame(23 / 3.6), "straighten"))
        self.assertIn("past 35", fp(self.frame(-0.8, 36.0), "rev_step:+0.10"))
        self.assertIsNone(fp(self.frame(-0.8, 34.0, gear=-1), "rev_brake:+0.10"))
        self.assertIn("past 110", fp(self.frame(0.7, 111.0), "max_artic:+1"))
        self.assertIn("moving forward", fp(self.frame(0.6), "rev_straight:0"))
        self.assertIn("moving backwards", fp(self.frame(-0.6), "turn:5:+0.25"))
        self.assertIn("engine gear 2", fp(self.frame(-0.4, gear=2), "rev_straight:1"))
        self.assertIn("engine gear -1", fp(self.frame(0.4, gear=-1), "straighten"))
        self.assertIsNone(fp(self.frame(-0.4, gear=0), "rev_straight:1"))  # clutch still open

    def test_gears(self):
        self.assertEqual(tm.gear_dir({"gear": 0, "gear_shown": -1}), tm.REVERSE)  # standing: the selection
        self.assertEqual(tm.gear_dir({"gear": 0, "gear_shown": 2}), tm.FORWARD)
        self.assertEqual(tm.gear_dir({"gear": 0, "gear_shown": 0}), tm.NEUTRAL)
        self.assertEqual(tm.gear_dir({"gear": -1, "gear_shown": -1}), tm.REVERSE)
        self.assertIsNone(tm.gear_dir({"gear": None}))
        self.assertEqual(tm.gear_candidates("automatic", tm.REVERSE)[0], ["gearreverse"])
        self.assertEqual(tm.gear_candidates("automatic", tm.FORWARD)[:2], [["gearup"], ["gearup"]])
        self.assertEqual(tm.gear_candidates(None, tm.REVERSE)[0], ["gearreverse"])
        self.assertEqual(tm.gear_candidates("automatic", tm.REVERSE, ["gear0", "gearreverse"]), [["gear0", "gearreverse"]])
        self.assertEqual(tm.gear_candidates("arcade", tm.REVERSE), [])

    def test_preflight(self):
        pad, keep = (-28550.0, -50000.0, -23450.0, -42000.0), tt.START_KEEP_M
        self.assertEqual(tm.preflight_problems([-25963.0, 20.0, -45981.0], True, "automatic", pad, keep), [])
        city = tm.preflight_problems([10234.0, 30.0, -8000.0], True, "automatic", pad, keep)
        self.assertEqual(len(city), 1)
        self.assertIn("not on the test pad", city[0])
        self.assertIn("-26000, -46000", city[0])
        edge = tm.preflight_problems([-28500.0, 20.0, -46000.0], True, "automatic", pad, keep)
        self.assertIn("not on the test pad", edge[0])
        self.assertIn("no trailer", tm.preflight_problems([-26000.0, 20.0, -46000.0], False, "automatic", pad, keep)[0])
        self.assertIn("arcade", tm.preflight_problems([-26000.0, 20.0, -46000.0], True, "arcade", pad, keep)[0])
        self.assertIn("no truck placement", tm.preflight_problems(None, True, "automatic", pad, keep)[0])


class PlanTest(unittest.TestCase):
    def test_turn_grid(self):
        grid = tm.turn_grid((0.25, 0.5, 0.75, 1.0), (5, 10, 15))
        self.assertEqual(grid, [(0.25, 5), (0.25, 10), (0.25, 15), (0.5, 5), (0.5, 10), (0.5, 15), (0.75, 5), (0.75, 10), (1.0, 5)])

    def test_plan_all_blocks(self):
        steps = tt.plan(None)
        labels = [s.label for s in steps]
        self.assertTrue(labels[0].startswith("start"))
        self.assertTrue(labels[-1].startswith("end"))
        self.assertEqual(sum(1 for s in steps if s.group == "turns"), 9 + 2)
        self.assertIn("steady turn, steering -0.25, 10 km/h", labels)
        self.assertIn("steady turn, full lock, 5 km/h", labels)
        self.assertEqual(sum(1 for s in steps if s.group == "reverse"), 1 + 3 + 4)
        self.assertEqual(sum(1 for s in steps if s.group == "steering"), 3)
        groups = [s.group for s in steps]
        self.assertLess(groups.index("turns"), groups.index("max"))
        self.assertLess(groups.index("steering"), groups.index("reverse"))
        minutes = sum(s.seconds for s in steps) / 60
        self.assertTrue(20 < minutes < 40, minutes)

    def test_plan_subset(self):
        steps = tt.plan(None, blocks={"reverse"}, rev_straights=1, rev_effs=(0.1,), tag="up")
        self.assertEqual([s.group for s in steps], ["start", "start", "reverse", "reverse", "reverse", "end"])
        steps = tt.plan(None, blocks={"turns"}, positions=(0.25,), speeds=(5,), mirror=())
        self.assertEqual([s.label for s in steps if s.group == "turns"], ["steady turn, steering +0.25, 5 km/h"])

    def test_trailer_geometry(self):
        tg = tm.TrailerGeometry(configs())
        self.assertAlmostEqual(tg.kingpin_z, -5.066)
        self.assertEqual(tg.liftable(), [0, 1])
        self.assertAlmostEqual(tg.axle_z() - tg.kingpin_z, (1.5416 + 2.8574 + 4.1614) / 3 + 5.066, places=6)
        self.assertAlmostEqual(tg.axle_z({0: False, 1: False}), (2.8574 + 4.1614) / 2)
        self.assertIn("trailer.0.wheel.on_ground[5]", tg.channels())


if __name__ == "__main__":
    unittest.main()
