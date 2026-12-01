"""Low-speed turning and reversing with a semitrailer on the OT test pad (P2-11b).

Blocks (--blocks, in this order):
  creep    D with no pedals from standstill: the creep speed (15 s, at most 30 m or 10 km/h)
  turns    forward steady turns, steering position x speed (0.25 / 0.5 up to 15 km/h, 0.75 up
           to 10, full lock at 5; 0.25 and 0.5 also to the right at 10 km/h). Each starts from a
           straight trailer and holds until the hitch angle stays within 0.3 deg for 3 s (after
           at least 24 m), or ends at 80 deg, 130 m or 110 s (a circle too tight for a steady
           trailer keeps folding it)
  max      full lock at 2.5 km/h until the hitch angle stops growing (4 s with less than 0.3 deg
           while moving) or reaches 100 deg: the largest articulation
  scurve   steering command +-1 between applied +-0.5 at 5 and 10 km/h, and +-0.3 between +-0.2
           at 5 km/h, three cycles, then command 0 for 2.5 s: steering rate and delay
  reverse  creep in R; reversing straight (steering 0, 3 km/h) until |hitch| 15 deg or 50 m, three
           times; reversing with steering +-0.1 and +-0.2 until |hitch| 25 deg (25 m, 45 s at most)
Every forward step starts with the trailer straightened at 10 km/h on a held heading; every
reversing step starts that way too and then shifts to reverse at standstill.

Gears: the core's game-control presses (loader 0.50.1, core 0.68.0; they need the pedals in this
epoch and the game window in front). For SDK shifter.type "automatic" reverse is gearreverse and
drive is gearup from R (R -> N -> D), as measured in the game (turn_model.GEAR_PRESSES). Standing,
the engine gear stays 0, so the displayed gear confirms the selection; once moving, an engine
gear or a direction against the selection stops the run. --reverse-press / --drive-press replace
the sequences. Reverse that does not show stops the run. A set parking brake is released with
the parkingbrake press at the start.

Stops (turn_model.frame_problem, besides sysid_drive's pad margin, manual input, pause, F11 and
the background-window wait): trailer disconnected, speed above 22 km/h, |hitch| above 35 deg in a
reversing phase or 110 deg elsewhere, moving against the gear's direction.

Usage: py -3 turn_test.py [--blocks creep,turns,max,scurve,reverse] [--tag up] [--view]
       py -3 turn_test.py --list        (the steps and their estimated time, no game)
Logs bridge/recordings/turn-<time>/frames.jsonl (with "hitch" and the trailer channels under
"x"), results.json (each measuring step's end), presses.json; analyze with analyze_turn.py.
"""
import argparse, json, math, time
from collections import deque
from types import SimpleNamespace

import sysid_drive as sd
from sysid_drive import Step, Stop, heading, steer_to
import turn_model as tm
from turn_model import DEG, FORWARD, REVERSE, gear_dir, hitch_angle, signed_speed

BLOCKS = ("creep", "turns", "max", "scurve", "reverse")
POSITIONS = (0.25, 0.5, 0.75, 1.0)
SPEEDS = (5, 10, 15)
MIRROR = ((0.25, 10), (0.5, 10))  # (position, km/h) also driven to the right
SCURVES = ((5, 1.0, 0.5), (10, 1.0, 0.5), (5, 0.3, 0.2))  # km/h, command size, applied steering where it turns
REV_STEP_EFFS = (0.1, -0.1, 0.2, -0.2)
REV_KMH = 3.0
STRAIGHTEN_KMH = 10.0
MAX_ARTIC_KMH = 2.5
CREEP_S, CREEP_CAP_KMH, CREEP_MAX_M = 15.0, 10.0, 30.0
STRAIGHT_DEG = 0.5
START_KEEP_M = sd.HARD_EDGE + 20  # the start must be this far inside the pad edge
CHANNELS = ["truck.brake.parking", "truck.trailer.lift_axle", "truck.light.reverse", "truck.input.throttle",
            "truck.input.brake", "truck.effective.clutch", "trailer.0.acceleration.angular"]


class TurnSession(sd.Session):
    """A sysid Session that also stops on turn_model.frame_problem and makes room at low speed."""

    def __init__(self, out):
        super().__init__(out)
        configs = json.loads((out / "configs.json").read_text())
        self.trailer = tm.TrailerGeometry(configs)
        self.shifter_kind = sd.shifter_type(self.client)
        self.extra += CHANNELS + self.trailer.channels()
        self.press_override = {}  # FORWARD / REVERSE -> control names
        self.presses, self.results, self.gear_used, self.moving_gear = [], [], {}, {}
        self.saved_shifter = None
        self.start_state = {}

    def _frame(self):
        r = super()._frame()
        problem = tm.frame_problem(r, self.phase)
        if problem:
            raise Stop(problem)
        return r

    def ensure_room(self, need_m):
        """Turn toward the pad centre at 10 km/h (not the 30 km/h U-turn) when the straight ahead is short."""
        if sd.room_ahead(self.last["pos"], self.goal) >= need_m:
            return
        ensure_forward(self)
        sd.turn_inward(self, radius=20.0)
        self.goal = heading(self.last)


# ---- building blocks ----------------------------------------------------------------------

def moved(a, b):
    return math.hypot(b["pos"][0] - a["pos"][0], b["pos"][2] - a["pos"][2]) if a["pos"] and b["pos"] else 0.0


def rev_pedals(s, r, v):
    """The speed PI on the reversing speed (in reverse gear the throttle drives backwards)."""
    return s.pedals(dict(r, speed=max(0.0, -signed_speed(r))), v)


def measure(s, phase, steer, kmh, stop, reverse=False, pedals=None, record=True):
    """Drive with steer(r, t) at kmh (forward or reversing) until stop(r, p) names a reason;
    p carries elapsed, dist (path length), hitch and the windows of turn_model's rules."""
    s.phase = phase
    v = kmh / 3.6
    r = s.frame()
    start, prev = time.monotonic(), r
    p = SimpleNamespace(elapsed=0.0, dist=0.0, hitch=hitch_angle(r), peak=0.0, steady=[], plateau=[])
    window = deque()
    while True:
        thr, brk = pedals(r) if pedals else rev_pedals(s, r, v) if reverse else s.pedals(r, v)
        s.send(steer(r, time.monotonic() - start), thr, brk)
        r = s.frame()
        p.dist += moved(prev, r)
        prev = r
        p.elapsed, p.hitch = time.monotonic() - start, hitch_angle(r)
        if abs(signed_speed(r)) > 0.3:  # the engine gear the selection really engaged, first seen moving
            s.moving_gear.setdefault("reverse" if signed_speed(r) < 0 else "drive", r.get("gear"))
        g = p.hitch or 0.0
        p.peak = max(p.peak, abs(g))
        window.append((p.elapsed, g, r["eff_steer"] or 0.0, p.dist))
        while window[0][0] < p.elapsed - max(tm.STEADY_WINDOW_S, tm.PLATEAU_S):
            window.popleft()
        p.steady = [(t, h, e) for t, h, e, _ in window if t >= p.elapsed - tm.STEADY_WINDOW_S]
        p.plateau = [(t, abs(h), d) for t, h, _, d in window if t >= p.elapsed - tm.PLATEAU_S]
        reason = stop(r, p)
        if reason:
            break
        if p.elapsed > 8.0 and p.dist < 0.3 and not pedals:
            raise Stop(f"truck does not move in {phase} (gear {r.get('gear')}, shown {r.get('gear_shown')})")
    if record:
        s.results.append({"phase": phase, "reason": reason, "distance_m": round(p.dist, 2), "seconds": round(p.elapsed, 2),
                          "hitch_end_deg": round(math.degrees(p.hitch), 2) if p.hitch is not None else None,
                          "hitch_peak_deg": round(math.degrees(p.peak), 2), "eff_end": r["eff_steer"],
                          "speed_kmh_end": round(signed_speed(r) * 3.6, 2)})
        print(f"{phase}: {reason} after {p.dist:.1f} m / {p.elapsed:.1f} s, hitch "
              f"{math.degrees(p.hitch or 0.0):+.1f} deg (peak {math.degrees(p.peak):.1f})", flush=True)
    return r, reason


def stand_still(s, phase, brake=0.5, timeout=25.0):
    """Brake to a standstill (steering to centre) and hold it 0.5 s."""
    s.phase = phase
    r, end, since = s.frame(), time.monotonic() + timeout, None
    while True:
        s.send(steer_to(r, 0.0), 0.0, max(brake, min(1.0, 0.3 + 0.1 * abs(signed_speed(r)))))
        r = s.frame()
        if abs(signed_speed(r)) < 0.05:
            since = since or time.monotonic()
            if time.monotonic() - since > 0.5:
                return r
        else:
            since = None
        if time.monotonic() > end:
            raise Stop(f"truck did not stop in {phase}")


def hold_still(s, seconds, phase, brake=0.5):
    s.phase = phase
    end, r = time.monotonic() + seconds, s.frame()
    while time.monotonic() < end:
        s.send(steer_to(r, 0.0), 0.0, brake)
        r = s.frame()
    return r


def press(s, control):
    """One game-control press through the core (100 ms down, 100 ms rest, in order)."""
    reply = s.client.request("drive", action="press", control=control, owner=s.lease, drive_owner=s.lease, epoch=s.epoch)
    s.presses.append({"control": control, "phase": s.phase, "accepted": reply.get("accepted"),
                      "reason": reply.get("reason"), "wall_time": time.time()})
    if not reply.get("accepted"):
        raise Stop(f"press {control} refused: {reply.get('reason')} (needs loader 0.50.1 + core 0.68.0 and the pedals "
                   f"in this epoch)")


def wait_gear(s, want, seconds, before):
    """Hold the brake until the gear direction settles on 3 frames in a row at `want`, or at
    another value than `before` (a step on the way, such as R -> N), or time out."""
    end, r, run, last = time.monotonic() + seconds, s.frame(), 0, None
    while time.monotonic() < end:
        s.send(steer_to(r, 0.0), 0.0, 0.5)
        r = s.frame()
        now = gear_dir(r)
        run = run + 1 if now == last else 1
        last = now
        if run >= 3 and (now == want or now != before):
            break
    return r


def engage(s, want):
    """Stop, then press the shifter type's sequences until the gear direction is `want`."""
    name = "drive" if want == FORWARD else "reverse"
    r = stand_still(s, f"gear:{name}:stop")
    s.vi = 0.0  # the speed PI's integral belongs to the other direction
    if gear_dir(r) == want:
        if want == FORWARD and s.saved_shifter:
            s.shifter, s.saved_shifter = s.saved_shifter, None
        return r
    if want == REVERSE and s.shifter:  # the harness's sequential shifting stays out of reverse
        s.shifter.release()
        s.saved_shifter, s.shifter = s.shifter, None
    tried = []
    for seq in tm.gear_candidates(s.shifter_kind, want, s.press_override.get(want)):
        s.phase = f"gear:{name}:{'+'.join(seq)}"
        before = gear_dir(r)
        for control in seq:
            press(s, control)
            r = hold_still(s, 0.35, s.phase)
        tried.append("+".join(seq))
        r = wait_gear(s, want, 2.5, before)
        if gear_dir(r) == want:
            s.gear_used[name] = ",".join(tried)  # every sequence pressed on the way (R -> N -> D is two)
            if want == FORWARD and s.saved_shifter:
                s.shifter, s.saved_shifter = s.saved_shifter, None
            print(f"{name} engaged after {s.gear_used[name]} (engine gear {r.get('gear')}, shown {r.get('gear_shown')})", flush=True)
            return r
    raise Stop(f"{name} not engaged after pressing {tried or 'nothing'} (shifter.type {s.shifter_kind}; engine gear "
               f"{r.get('gear')}, shown {r.get('gear_shown')})")


def ensure_forward(s):
    if gear_dir(s.last) not in (FORWARD, None):
        engage(s, FORWARD)


def parked(r):
    return (r.get("x") or {}).get("truck.brake.parking") is True


def release_parking_brake(s):
    r = s.last
    if not parked(r):
        return
    s.phase = "parking brake"
    press(s, "parkingbrake")
    end = time.monotonic() + 3.0
    while parked(r):
        if time.monotonic() > end:
            raise Stop("parking brake still on after pressing parkingbrake")
        s.send(steer_to(r, 0.0), 0.0, 0.5)
        r = s.frame()


def room_behind(s):
    return sd.room_ahead(s.last["pos"], s.goal + math.pi)


def straighten(s, min_m=25.0, max_m=90.0, kmh=STRAIGHTEN_KMH):
    """Forward on a held heading until the trailer is straight (|hitch| < 0.5 deg, wheels centred)."""
    ensure_forward(s)
    s.ensure_room(max_m + 80)
    s.goal = heading(s.last)
    hold = s.hold()

    def stop(r, p):
        if p.dist >= min_m and p.hitch is not None and abs(p.hitch) < STRAIGHT_DEG * DEG and abs(r["eff_steer"] or 0) < 0.03:
            return "straight"
        return "distance" if p.dist >= max_m else None
    return measure(s, "straighten", lambda r, t: hold(r, t), kmh, stop, record=False)


def straighten_for_reverse(s, need_m):
    """Straighten, driving further when the pad behind is shorter than need_m."""
    straighten(s, min_m=30.0)
    short = need_m - room_behind(s)
    if short > 0:
        straighten(s, min_m=short + 10, max_m=short + 60)


# ---- steps --------------------------------------------------------------------------------

def start(s):
    r = s.drive(1.0, 0.0, lambda r, t: steer_to(r, 0.0), "settle")
    if r["pos"] is None:
        raise Stop("no placement channel")
    if not tm.on_pad(r["pos"], sd.PAD, START_KEEP_M):
        raise Stop(f"truck at x={r['pos'][0]:.0f} z={r['pos'][2]:.0f} is not on the test pad")
    if hitch_angle(r) is None:
        raise Stop("no connected trailer (trailer.0.connected)")
    x = r.get("x") or {}
    s.start_state = {"gear": r.get("gear"), "gear_shown": r.get("gear_shown"), "parking_brake": x.get("truck.brake.parking"),
                     "trailer_lift_axle": x.get("truck.trailer.lift_axle"), "hitch_deg": math.degrees(hitch_angle(r)),
                     "trailer_wheels_on_ground": {k: v for k, v in x.items() if k.startswith("trailer.0.wheel.on_ground")},
                     "truck_lift_axle": x.get("truck.lift_axle"), "shifter_type": s.shifter_kind, "trailer_id": s.trailer.id}
    print("start:", json.dumps(s.start_state), flush=True)
    release_parking_brake(s)
    ensure_forward(s)
    s.goal = heading(s.last)
    if sd.room_ahead(s.last["pos"], s.goal) < 300:
        sd.turn_inward(s, 20.0)
        s.goal = heading(s.last)
    r = s.drive(6.0, 8 / 3.6, s.hold(), "launch")
    if signed_speed(r) < 1.0:
        raise Stop("truck did not move forward under throttle (parking brake? gear?)")
    straighten(s)


def creep(s, want):
    name = "D" if want == FORWARD else "R"
    if want == FORWARD:
        straighten(s, min_m=15.0)
    else:
        straighten_for_reverse(s, CREEP_MAX_M + 30)
    engage(s, want)
    hold_still(s, 1.5, f"creep_hold:{name}")
    s.goal = heading(s.last)
    hold = s.hold()

    def steer(r, t):
        return hold(r, t) if want == FORWARD and signed_speed(r) > 0.5 else steer_to(r, 0.0)

    def stop(r, p):
        if abs(signed_speed(r)) * 3.6 > CREEP_CAP_KMH:
            return "speed cap"
        if want == REVERSE and p.hitch is not None and abs(p.hitch) >= tm.REV_STRAIGHT_LIMIT_DEG * DEG:
            return "hitch limit"
        if p.dist >= CREEP_MAX_M:
            return "distance"
        return "time" if p.elapsed >= CREEP_S else None
    measure(s, f"creep:{name}", steer, 0.0, stop, pedals=lambda r: (0.0, 0.0))
    stand_still(s, f"creep_stop:{name}")


def steady_turn(s, kmh, eff):
    straighten(s)
    v = kmh / 3.6
    s.drive(3.0, v, s.hold(), f"settle:{kmh}:{eff:+.2f}")
    if abs(eff) >= 1.0:
        steer = lambda r, t: math.copysign(1.0, eff)  # noqa: E731  full command: the steering's own end
    else:
        steer = lambda r, t: steer_to(r, eff)  # noqa: E731
    measure(s, f"turn:{kmh}:{eff:+.2f}", steer, kmh, lambda r, p: tm.turn_stop(p.steady, p.dist, p.elapsed, p.hitch))


def max_articulation(s, side=1):
    straighten(s)
    s.drive(4.0, MAX_ARTIC_KMH / 3.6, s.hold(), "settle:max")
    measure(s, f"max_artic:{side:+d}", lambda r, t: float(side), MAX_ARTIC_KMH,
            lambda r, p: tm.max_artic_stop(p.plateau, p.dist, p.elapsed, p.hitch))
    stand_still(s, "max_artic_stop")
    straighten(s, min_m=30.0, max_m=110.0, kmh=5.0)


def s_curve(s, kmh, size, amp, flips=6):
    straighten(s)
    v = kmh / 3.6
    s.drive(3.0, v, s.hold(), f"settle:s:{kmh}:{size:.1f}")
    state = {"sign": 1.0, "flips": 0, "since": 0.0}

    def steer(r, t):
        # Turn the command around where the applied steering reaches the amplitude (or after 4 s
        # when it cannot), six times: three full cycles.
        if state["flips"] < flips and (state["sign"] * (r["eff_steer"] or 0.0) >= amp or t - state["since"] > 4.0):
            state["sign"], state["flips"], state["since"] = -state["sign"], state["flips"] + 1, t
        return state["sign"] * size
    measure(s, f"scurve:{kmh}:{size:.1f}:{amp:.2f}", steer, kmh,
            lambda r, p: "done" if state["flips"] >= flips else "distance" if p.dist > 150 else None)
    s.drive(2.5, v, lambda r, t: 0.0, f"scurve_release:{kmh}:{size:.1f}")


def reverse_straight(s, i):
    straighten_for_reverse(s, tm.REV_STRAIGHT_MAX_M + 20)
    engage(s, REVERSE)
    measure(s, f"rev_straight:{i}", lambda r, t: steer_to(r, 0.0), REV_KMH,
            lambda r, p: tm.rev_stop(p.hitch, p.dist, p.elapsed, tm.REV_STRAIGHT_LIMIT_DEG, tm.REV_STRAIGHT_MAX_M),
            reverse=True)
    stand_still(s, f"rev_brake:{i}")


def reverse_step(s, eff):
    straighten_for_reverse(s, tm.REV_STEP_MAX_M + 25)
    engage(s, REVERSE)
    r, reason = measure(s, f"rev_lead:{eff:+.2f}", lambda r, t: steer_to(r, 0.0), REV_KMH,
                        lambda r, p: "lead" if p.elapsed >= 2.5 and p.dist >= 1.5 else tm.rev_stop(p.hitch, p.dist, p.elapsed, 8.0, 10.0),
                        reverse=True, record=False)
    if reason != "lead":
        s.results.append({"phase": f"rev_step:{eff:+.2f}", "reason": f"skipped: lead ended by {reason}"})
    else:
        measure(s, f"rev_step:{eff:+.2f}", lambda r, t: steer_to(r, eff), REV_KMH,
                lambda r, p: tm.rev_stop(p.hitch, p.dist, p.elapsed, tm.REV_STEP_LIMIT_DEG, tm.REV_STEP_MAX_M), reverse=True)
    stand_still(s, f"rev_brake:{eff:+.2f}")


def end(s):
    stand_still(s, "end:stop")
    ensure_forward(s)
    hold_still(s, 1.0, "end")


# ---- plan ---------------------------------------------------------------------------------

def turn_seconds(kmh, eff):
    """Straighten (about 15 s) + settle 3 s + the turn's distance (longer the nearer the
    critical radius) at kmh."""
    metres = 40.0 if abs(eff) <= 0.3 else 80.0 if abs(eff) <= 0.5 else 25.0
    return 18 + metres / (kmh / 3.6)


def plan(s, blocks=BLOCKS, positions=POSITIONS, speeds=SPEEDS, mirror=MIRROR, rev_straights=3, rev_effs=REV_STEP_EFFS,
         tag="keep"):
    """The step list (s is only used when a step runs)."""
    steps = [] if tag == "keep" else [Step(f"lift axle {tag} at standstill", "start", 6, lambda: sd.set_tag(s, tag == "down"))]
    steps.append(Step("start: pad, trailer, parking brake, drive, straighten", "start", 40, lambda: start(s)))
    if "creep" in blocks:
        steps.append(Step("creep in D, no pedals, 15 s", "creep", 45, lambda: creep(s, FORWARD)))
    if "turns" in blocks:
        grid = tm.turn_grid(positions, speeds) + [(-p, k) for p, k in mirror if p in positions and k in speeds]
        for eff, kmh in grid:
            what = "full lock" if abs(eff) >= 1 else f"steering {eff:+.2f}"
            steps.append(Step(f"steady turn, {what}, {kmh} km/h", "turns", turn_seconds(kmh, eff),
                              lambda e=eff, k=kmh: steady_turn(s, k, e)))
    if "max" in blocks:
        steps.append(Step(f"largest articulation, full lock at {MAX_ARTIC_KMH} km/h", "max", 100, lambda: max_articulation(s)))
    if "scurve" in blocks:
        for kmh, size, amp in SCURVES:
            steps.append(Step(f"S-curve, command +-{size:.1f} between +-{amp:.2f}, {kmh} km/h", "steering", 35,
                              lambda k=kmh, z=size, a=amp: s_curve(s, k, z, a)))
    if "reverse" in blocks:
        steps.append(Step("creep in R, no pedals, 15 s", "reverse", 50, lambda: creep(s, REVERSE)))
        for i in range(rev_straights):
            steps.append(Step(f"reverse straight {i + 1}: steering 0, {REV_KMH:.0f} km/h, to 15 deg or 50 m", "reverse", 85,
                              lambda i=i: reverse_straight(s, i)))
        for eff in rev_effs:
            steps.append(Step(f"reverse steering step {eff:+.2f}, to 25 deg", "reverse", 55, lambda e=eff: reverse_step(s, e)))
    steps.append(Step("end: drive gear, stop", "end", 10, lambda: end(s)))
    return steps


# ---- main ---------------------------------------------------------------------------------

def read_preflight(client):
    """(position, trailer connected, shifter type) over the ot pipe, without the OT_State ring."""
    def value(field):
        try:
            v = client.read(field)
        except Exception:
            return None
        return v.get("value") if v.get("available") else None
    placement = value("truck.world.placement")
    pos = placement.get("position_m") if isinstance(placement, dict) else None
    return pos, value("trailer.0.connected"), sd.shifter_type(client)


def values(text, kind):
    return [kind(x) for x in text.split(",") if x.strip()]


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--blocks", default=",".join(BLOCKS), help="comma-separated, from " + ",".join(BLOCKS))
    p.add_argument("--positions", default="0.25,0.5,0.75,1", help="steering positions of the steady turns (1 = full lock)")
    p.add_argument("--speeds", default="5,10,15", help="km/h of the steady turns")
    p.add_argument("--no-mirror", action="store_true", help="skip the right-hand turns")
    p.add_argument("--rev-straights", type=int, default=3)
    p.add_argument("--rev-steps", default="0.1,-0.1,0.2,-0.2", help="applied steering of the reversing steps")
    p.add_argument("--tag", choices=("keep", "up", "down"), default="keep", help="truck lift axle for the run")
    p.add_argument("--reverse-press", default="", help="comma-separated presses that engage reverse (skips the candidates)")
    p.add_argument("--drive-press", default="", help="comma-separated presses that engage drive")
    p.add_argument("--list", action="store_true", help="print the steps and their estimated time, then exit (no game)")
    p.add_argument("--view", action="store_true", help="open the progress viewer in a new PowerShell window")
    a = p.parse_args()
    blocks = set(values(a.blocks, str.strip))
    args = dict(blocks=blocks, positions=values(a.positions, float), speeds=values(a.speeds, int),
                mirror=() if a.no_mirror else MIRROR, rev_straights=a.rev_straights, rev_effs=values(a.rev_steps, float), tag=a.tag)
    if a.list:
        steps = plan(None, **args)
        for st in steps:
            print(f"{st.seconds:6.0f} s  {st.group:9s} {st.label}")
        print(f"{len(steps)} steps, about {sum(st.seconds for st in steps) / 60:.0f} min")
        return
    pos, connected, shifter = read_preflight(sd.Client(timeout=1.0))
    problems = tm.preflight_problems(pos, connected, shifter, sd.PAD, START_KEEP_M)
    if problems:
        raise SystemExit("not starting:\n  " + "\n  ".join(problems))
    s = sd.open_session("turn", cls=TurnSession)
    if a.reverse_press:
        s.press_override[REVERSE] = values(a.reverse_press, str.strip)
    if a.drive_press:
        s.press_override[FORWARD] = values(a.drive_press, str.strip)
    if s.trailer.id is None:
        print("warning: no trailer configuration in configs.json", flush=True)
    s.steps = plan(s, **args)

    def finish(s):
        (s.out / "results.json").write_text(json.dumps({"start": s.start_state, "gear_used": s.gear_used,
                                                        "moving_engine_gear": s.moving_gear, "results": s.results}, indent=1))
        (s.out / "presses.json").write_text(json.dumps(s.presses, indent=1))
        print("gears:", s.gear_used, "engine gear when moving:", s.moving_gear, flush=True)
        print("log", s.out / "frames.jsonl", flush=True)
    sd.execute(s, "all steps finished", view=a.view, focus_first=True, step_lines=True, done_line=True, finish=finish)


if __name__ == "__main__":
    main()
