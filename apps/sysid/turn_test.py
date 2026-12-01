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

Two more blocks for yard manoeuvres (P2-11c, yard_model.py; not in the default --blocks):
  crawl    with the trailer, in D and then in R: throttle steps 0.05-0.3 from standstill (12 s,
           6 km/h or 15 m), the harness's speed PI holding 1, 2 and 3 km/h (25 s or 20 m), and
           brake steps 0 (coasting), 0.1, 0.2, 0.3 from a steady 3 km/h to standstill. In R the
           steering holds the hitch angle near 0 and the trailer on its heading; a reversing step
           ends at |hitch| 12 deg and the next one straightens again when it starts past 4 deg
  couple   straighten, stop, detach with the attach press; per offset (lateral m, angle deg, by
           default 0/0, 0.3/0, 0.6/0, 0/5, 0/10, 0.3/5, 0.6/10) pull the truck alone 16 m out
           along a line that ends at that offset from the kingpin, reverse along it (2 km/h,
           1 km/h for the last 0.6 m before each press) and press attach standing at fifth-wheel
           gaps 3.0, 2.0, 1.2, 0.6, 0.2 and -0.25 m ahead of the kingpin until trailer.0.connected
           turns true; then detach again for the next offset. It always ends with an approach at
           offset 0 that re-attaches the trailer (gaps 1.2 ... -0.25, twice at most; otherwise
           the run stops and says so). An attempt ends when the fifth wheel passes the kingpin by
           0.5 m or the truck is 1.5 m off its line; above 6 km/h the run stops. While detached
           the parked trailer's pose is the SDK's when it reports one within 3 m of where the
           trailer was left, else the pose remembered at the detach press.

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
       py -3 turn_test.py --blocks crawl,couple [--view]
       py -3 turn_test.py --list        (the steps and their estimated time, no game)
Logs bridge/recordings/turn-<time>/frames.jsonl (with "hitch" and the trailer channels under
"x"), results.json (each measuring step's end, each attach press), presses.json; analyze with
analyze_turn.py (the first five blocks) and analyze_yard.py (crawl, couple).
"""
import argparse, json, math, time
from collections import deque
from types import SimpleNamespace

import sysid_drive as sd
from sysid_drive import Step, Stop, heading, steer_to
import turn_model as tm
from turn_model import DEG, FORWARD, REVERSE, gear_dir, hitch_angle, local_to_world, signed_speed
import yard_model as ym

BLOCKS = ("creep", "turns", "max", "scurve", "reverse")
YARD_BLOCKS = ("crawl", "couple")  # P2-11c, only when named in --blocks
ALL_BLOCKS = BLOCKS + YARD_BLOCKS
POSITIONS = (0.25, 0.5, 0.75, 1.0)
SPEEDS = (5, 10, 15)
MIRROR = ((0.25, 10), (0.5, 10))  # (position, km/h) also driven to the right
SCURVES = ((5, 1.0, 0.5), (10, 1.0, 0.5), (5, 0.3, 0.2))  # km/h, command size, applied steering where it turns
REV_STEP_EFFS = (0.1, -0.1, 0.2, -0.2)
REV_KMH = 3.0
STRAIGHTEN_KMH = 10.0
DETACH_PRESSES, DETACH_RETRY_PAUSE_S = 1, 3.0  # one attach press: a second one re-couples (see detach)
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
        # crawl / couple: the hooks (SDK configuration), the truck's rear no-slip point (front axle
        # + L1, docs/29), the remembered pose of the detached trailer, speed controllers per gear.
        self.fifth_wheel = ym.hook_of(json.loads((out / "truck_config.json").read_text()))
        self.kingpin = ym.hook_of(ym.trailer_config(configs))
        self.z_P = self.geometry.front + ym.L1_0
        self.detached_ok, self.parked_trailer, self.rev_goal, self.speed_ctl = False, None, None, {}

    def _frame(self):
        r = super()._frame()
        problem = tm.frame_problem(r, self.phase, self.detached_ok)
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


# ---- crawl: low-speed pedal response with the trailer (P2-11c) -----------------------------

def gear_name(want):
    return "D" if want == FORWARD else "R"


def trailer_heading(r):
    tp = tm.trailer_placement(r)
    return tp["euler_rotations"][0] * 2 * math.pi if tp else None


def crawl_steer(s, want):
    """D: the heading hold; R: the hitch angle near 0 and the trailer on s.rev_goal."""
    if want == FORWARD:
        return s.hold()
    goal = s.rev_goal

    def steer(r, t):
        g, th = hitch_angle(r), trailer_heading(r)
        if g is None or th is None or goal is None:
            return steer_to(r, 0.0)
        return steer_to(r, ym.reverse_trailer_steer(g, math.remainder(th - goal, 2 * math.pi)))
    return steer


def crawl_ready(s, want):
    """Standing in the gear for `want` with room for a step: D turns toward the pad centre when
    the straight ahead is short; R straightens forward first when the gear is not R yet, the hitch
    angle is past CRAWL_REV_START_DEG or the pad behind is short."""
    stand_still(s, "crawl:halt")
    if want == FORWARD:
        ensure_forward(s)
        s.ensure_room(ym.CRAWL_ROOM_M)
        return
    g = hitch_angle(s.last)
    if (gear_dir(s.last) != REVERSE or g is None or abs(g) > ym.CRAWL_REV_START_DEG * DEG
            or room_behind(s) < ym.CRAWL_ROOM_M):
        straighten_for_reverse(s, ym.CRAWL_REV_BLOCK_M if s.rev_goal is None else ym.CRAWL_ROOM_M + 20)
        engage(s, REVERSE)
        s.rev_goal = trailer_heading(s.last)


def speed_pedals(s, want, kmh):
    """The harness's speed PI on the forward or the reversing speed, its integral cleared."""
    s.vi, s.vi_us = 0.0, None
    v = kmh / 3.6
    return (lambda r: s.pedals(r, v)) if want == FORWARD else (lambda r: rev_pedals(s, r, v))


def crawl_pedal(s, want, thr):
    """A throttle step from standstill until 6 km/h, 15 m or 12 s, then the brake."""
    crawl_ready(s, want)
    d = gear_name(want)
    hold_still(s, ym.CRAWL_REST_S, f"crawl:{d}:rest")
    measure(s, f"crawl:{d}:pedal:{thr:.2f}", crawl_steer(s, want), 0.0,
            lambda r, p: ym.pedal_stop(abs(signed_speed(r)), p.dist, p.elapsed, p.hitch, want == REVERSE),
            pedals=lambda r: (thr, 0.0))
    stand_still(s, f"crawl:{d}:halt")


def crawl_hold(s, want, kmh):
    """The harness's speed PI holding kmh from standstill for 25 s or 20 m."""
    crawl_ready(s, want)
    d = gear_name(want)
    hold_still(s, ym.CRAWL_REST_S, f"crawl:{d}:rest")
    measure(s, f"crawl:{d}:hold:{kmh:g}", crawl_steer(s, want), kmh,
            lambda r, p: ym.hold_stop(p.dist, p.elapsed, p.hitch, want == REVERSE), pedals=speed_pedals(s, want, kmh))
    stand_still(s, f"crawl:{d}:halt")


def crawl_brake(s, want, b):
    """Steady at 3 km/h (the speed PI), then throttle 0 and brake b until standing 0.5 s."""
    crawl_ready(s, want)
    d = gear_name(want)
    hold_still(s, ym.CRAWL_REST_S, f"crawl:{d}:rest")
    steer, pre, stopped = crawl_steer(s, want), {}, {}
    r, reason = measure(s, f"crawl:{d}:pre:{b:.2f}", steer, ym.PRE_KMH,
                        lambda r, p: ym.pre_stop(abs(signed_speed(r)), p.elapsed, p.hitch, want == REVERSE, pre),
                        pedals=speed_pedals(s, want, ym.PRE_KMH), record=False)
    kmh = abs(signed_speed(r)) * 3.6
    if reason == "hitch limit" or kmh < ym.PRE_MIN_KMH:
        s.results.append({"phase": f"crawl:{d}:brake:{b:.2f}", "reason": f"skipped: run-up ended by {reason} at {kmh:.1f} km/h"})
    else:
        measure(s, f"crawl:{d}:brake:{b:.2f}", steer, 0.0, lambda r, p: ym.brake_stop(abs(signed_speed(r)), p.elapsed, stopped),
                pedals=lambda r: (0.0, b))
    stand_still(s, f"crawl:{d}:halt")


# ---- couple: attach tolerance with the truck alone (P2-11c) --------------------------------

def connected(r):
    return (r.get("x") or {}).get("trailer.0.connected") is True


def trailer_now(s, r):
    """(pose, source) of the trailer: the frame's while connected ("connected") or while the SDK
    reports the parked trailer within LIVE_TRUST_M of where it was left ("live"), else the pose
    remembered at the detach press ("remembered")."""
    live = ym.placement_pose((r.get("x") or {}).get("trailer.0.world.placement"))
    if connected(r):
        return live, "connected"
    parked = s.parked_trailer
    if live and parked and ym.pose_distance(live, parked) < ym.LIVE_TRUST_M:
        return live, "live"
    return parked, "remembered"


def couple_rel(s, r):
    trailer, source = trailer_now(s, r)
    truck = ym.truck_pose(r)
    if trailer is None or truck is None or s.fifth_wheel is None or s.kingpin is None:
        raise Stop("no truck or trailer pose, or no hook positions in the SDK configuration, for the coupling")
    return ym.relative(truck, trailer, s.fifth_wheel, s.kingpin), source


def on_line(s, r, line):
    """(left offset of the truck's rear no-slip point, heading error, fifth wheel ahead of the line's end)."""
    truck = ym.truck_pose(r)
    px, pz = local_to_world(truck[0], truck[2], truck[3], 0.0, s.z_P)
    fx, fz = local_to_world(truck[0], truck[2], truck[3], s.fifth_wheel[0], s.fifth_wheel[2])
    e, dpsi, _ = ym.line_errors(line, px, pz, truck[3])
    return e, dpsi, ym.line_errors(line, fx, fz, truck[3])[2]


def speed_ctl(s, want):
    ctl = s.speed_ctl.setdefault(want, ym.CrawlSpeed())
    ctl.reset()
    return ctl


def frame_dt(r, prev):
    return min(0.1, max(0.0, (r["sim_us"] - prev["sim_us"]) / 1e6))


def couple_speed_check(r):
    kmh = abs(signed_speed(r)) * 3.6
    if kmh > ym.COUPLE_CAP_KMH:
        raise Stop(f"{kmh:.1f} km/h above the {ym.COUPLE_CAP_KMH:.0f} km/h cap of the couple block in {r['phase']}")


def halt(s, phase, timeout=15.0):
    """Brake to a standstill without moving the steering, held 0.5 s."""
    s.phase = phase
    r, end, since = s.frame(), time.monotonic() + timeout, None
    while True:
        s.send(0.0, 0.0, 0.5)
        r = s.frame()
        if abs(signed_speed(r)) < ym.STOPPED_MPS:
            since = since or time.monotonic()
            if time.monotonic() - since > 0.5:
                return r
        else:
            since = None
        if time.monotonic() > end:
            raise Stop(f"truck did not stop in {phase}")


def detach(s, i):
    """Standing, press attach to leave the trailer; remember where it stands."""
    r = halt(s, f"couple:halt:{i}")
    if not connected(r):
        return r
    truck, trailer = ym.truck_pose(r), ym.placement_pose(r["x"].get("trailer.0.world.placement"))
    joint = ym.relative(truck, trailer, s.fifth_wheel, s.kingpin) if truck and trailer and s.fifth_wheel and s.kingpin else None
    s.detached_ok, s.parked_trailer = True, trailer
    s.phase = f"couple:detach:{i}"
    # One press: the game lowers the legs before it lets go, 3-6 s in 1.62 (DETACH_WAIT_S 10 s). A
    # second press during that time re-couples the trailer at once (2026-12-01: a run that pressed again
    # after 3 s re-coupled every time and dragged the trailer), hence DETACH_PRESSES 1.
    start = time.monotonic()
    for attempt in range(1, DETACH_PRESSES + 1):
        press(s, "attach")
        pressed = time.monotonic()
        while connected(r) and time.monotonic() - pressed <= ym.DETACH_WAIT_S:
            s.send(0.0, 0.0, 0.5)
            r = s.frame()
        if not connected(r):
            break
        if attempt == DETACH_PRESSES:
            raise Stop(f"trailer still connected after {DETACH_PRESSES} attach presses (an owned trailer without a job?)")
        print(f"detach: still connected {ym.DETACH_WAIT_S:.0f} s after press {attempt}; pressing again in {DETACH_RETRY_PAUSE_S:.0f} s", flush=True)
        r = hold_still(s, DETACH_RETRY_PAUSE_S, s.phase)
    seconds = time.monotonic() - start
    r = hold_still(s, 2.0, s.phase)
    if connected(r):
        raise Stop("the trailer re-coupled within 2 s of detaching")
    live = ym.placement_pose((r.get("x") or {}).get("trailer.0.world.placement"))
    entry = {"phase": s.phase, "seconds": round(seconds, 2), "trailer_pose": [round(v, 4) for v in trailer] if trailer else None,
             "placement_after_detach": None if live is None else "same" if ym.pose_distance(live, trailer) < 0.05 else "moved",
             "placement_after_detach_m": round(ym.pose_distance(live, trailer), 3) if live and trailer else None}
    if joint:  # fifth wheel to kingpin with the configured hooks while connected: 0 when both are right
        entry["connected_joint"] = {k: round(v if k != "angle" else math.degrees(v), 4) for k, v in joint.items()}
    s.results.append(entry)
    print(f"detached in {seconds:.2f} s; trailer placement after detaching: {entry['placement_after_detach']}", flush=True)
    return r


def pull_out(s, i, line):
    """Forward (truck alone) along the line until the fifth wheel is PULL_OUT_M ahead of its end and
    the truck is on it, then stop."""
    ensure_forward(s)
    ctl = speed_ctl(s, FORWARD)
    s.phase = f"couple:out:{i}"
    r = prev = s.frame()
    start = time.monotonic()
    while True:
        e, dpsi, along = on_line(s, r, line)
        aligned = abs(e) < ym.OUT_LINE_M and abs(dpsi) < ym.OUT_HEADING_DEG * DEG
        if along >= ym.PULL_OUT_M and (aligned or along >= ym.PULL_OUT_M + ym.PULL_OUT_EXTRA_M):
            break
        if time.monotonic() - start > ym.OUT_MAX_S:
            raise Stop(f"pull-out {i} did not reach the start of its line in {ym.OUT_MAX_S:.0f} s")
        thr, brk = ctl.update(max(0.0, signed_speed(r)), ym.OUT_KMH / 3.6, frame_dt(r, prev))
        s.send(steer_to(r, ym.line_steer(e, dpsi, True)), thr, brk)
        prev, r = r, s.frame()
        couple_speed_check(r)
    return halt(s, f"couple:halt:{i}")


def press_attach(s, i, planned, offset):
    """Standing, press attach and wait for trailer.0.connected; log the relative pose."""
    s.phase = f"couple:press:{i}:{planned:+.2f}"
    r = s.frame()
    rel, source = couple_rel(s, r)
    before = trailer_now(s, r)[0]
    press(s, "attach")
    start, t_conn = time.monotonic(), None
    while True:
        s.send(0.0, 0.0, 0.5)
        r = s.frame()
        now = time.monotonic() - start
        if t_conn is None and connected(r):
            t_conn = now
        if (t_conn is not None and now - t_conn >= ym.CONNECTED_SETTLE_S) or (t_conn is None and now >= ym.ATTACH_WAIT_S):
            break
    entry = {"phase": s.phase, "attempt": i, "offset_lateral_m": offset[0], "offset_angle_deg": offset[1], "planned_gap_m": planned,
             "lateral_m": round(rel["lateral"], 4), "gap_m": round(rel["gap"], 4), "angle_deg": round(math.degrees(rel["angle"]), 3),
             "height_m": round(rel["height"], 4), "distance_m": round(rel["distance"], 4), "trailer_pose_source": source,
             "connected": t_conn is not None, "connect_s": None if t_conn is None else round(t_conn, 2)}
    if t_conn is not None:
        after = ym.placement_pose(r["x"].get("trailer.0.world.placement"))
        if after and before:
            entry["trailer_moved_m"] = round(ym.pose_distance(after, before), 4)
            entry["trailer_turned_deg"] = round(math.degrees(math.remainder(after[3] - before[3], 2 * math.pi)), 3)
            joint = ym.relative(ym.truck_pose(r), after, s.fifth_wheel, s.kingpin)
            entry["joint_after"] = {"lateral_m": round(joint["lateral"], 4), "gap_m": round(joint["gap"], 4),
                                    "height_m": round(joint["height"], 4)}
    s.results.append(entry)
    print(f"attach at gap {rel['gap']:+.2f} m, lateral {rel['lateral']:+.2f} m, angle {math.degrees(rel['angle']):+.1f} deg, "
          f"height {rel['height']:+.3f} m ({source}): {'connected' if entry['connected'] else 'not connected'}", flush=True)
    return entry["connected"]


def approach(s, i, line, gaps, offset):
    """Reverse along the line (truck alone) and press attach standing at each planned gap.
    (connected, why it ended)."""
    engage(s, REVERSE)
    ctl = speed_ctl(s, REVERSE)
    k, start = 0, time.monotonic()
    r = prev = s.frame()
    while k < len(gaps):
        if connected(r):  # the game coupled without a press (advanced coupling)
            s.results.append({"phase": f"couple:auto:{i}", "attempt": i, "offset_lateral_m": offset[0],
                              "offset_angle_deg": offset[1], "connected": True})
            halt(s, f"couple:halt:{i}")
            return True, "connected without a press"
        rel, _ = couple_rel(s, r)
        e, dpsi, _ = on_line(s, r, line)
        if rel["gap"] < -ym.OVERSHOOT_M:
            halt(s, f"couple:halt:{i}")
            return False, f"fifth wheel {-rel['gap']:.2f} m past the kingpin"
        if abs(e) > ym.LINE_LOST_M:
            halt(s, f"couple:halt:{i}")
            return False, f"{e:+.2f} m off the line"
        if rel["gap"] <= gaps[k] + ym.PRESS_MARGIN_M:
            halt(s, f"couple:halt:{i}")
            if press_attach(s, i, gaps[k], offset):
                return True, f"connected at the press for gap {gaps[k]:+.2f}"
            k += 1
            ctl.reset()
            r = prev = s.frame()
            continue
        near = rel["gap"] - gaps[k] < ym.NEAR_M
        s.phase = f"couple:{'near' if near else 'rev'}:{i}"
        thr, brk = ctl.update(max(0.0, -signed_speed(r)), (ym.NEAR_KMH if near else ym.APPROACH_KMH) / 3.6, frame_dt(r, prev))
        s.send(steer_to(r, ym.line_steer(e, dpsi, False)), thr, brk)
        prev, r = r, s.frame()
        couple_speed_check(r)
        if time.monotonic() - start > ym.APPROACH_MAX_S:
            raise Stop(f"approach {i} took longer than {ym.APPROACH_MAX_S:.0f} s")
    halt(s, f"couple:halt:{i}")
    return False, "no press connected"


def couple_attempt(s, i, offset, gaps):
    """Detach (when connected), pull out along the line for `offset`, reverse and press. A retried
    attempt starts over from wherever the truck stands."""
    s.detached_ok = True
    r = detach(s, i)
    trailer, source = trailer_now(s, r)
    if trailer is None:
        raise Stop("no pose of the parked trailer")
    line = ym.approach_line(trailer, s.kingpin, offset[0], offset[1] * DEG)
    pull_out(s, i, line)
    ok, why = approach(s, i, line, gaps, offset)
    s.results.append({"phase": f"couple:attempt:{i}", "offset_lateral_m": offset[0], "offset_angle_deg": offset[1],
                      "connected": ok, "end": why, "trailer_pose_source": source,
                      "breakaway_throttle": {gear_name(w): (round(c.breakaway, 3) if c.breakaway else None) for w, c in s.speed_ctl.items()}})
    print(f"couple {i} (lateral {offset[0]:+.2f} m, angle {offset[1]:+.1f} deg): {why}", flush=True)
    return ok


def couple_setup(s):
    if connected(s.last):  # a retried step may find the trailer already left
        straighten(s, min_m=20.0)
    detach(s, 0)


def couple_final(s, i):
    for k in range(ym.FINAL_TRIES):
        if couple_attempt(s, i + k, (0.0, 0.0), ym.FINAL_GAPS):
            s.detached_ok = False
            return
    raise Stop(f"trailer not re-attached after {ym.FINAL_TRIES} approaches at offset 0: back up to it and press T")


# ---- plan ---------------------------------------------------------------------------------

def turn_seconds(kmh, eff):
    """Straighten (about 15 s) + settle 3 s + the turn's distance (longer the nearer the
    critical radius) at kmh."""
    metres = 40.0 if abs(eff) <= 0.3 else 80.0 if abs(eff) <= 0.5 else 25.0
    return 18 + metres / (kmh / 3.6)


def plan(s, blocks=BLOCKS, positions=POSITIONS, speeds=SPEEDS, mirror=MIRROR, rev_straights=3, rev_effs=REV_STEP_EFFS,
         tag="keep", throttles=ym.CRAWL_THROTTLES, holds=ym.CRAWL_HOLDS_KMH, brakes=ym.CRAWL_BRAKES,
         offsets=ym.COUPLE_OFFSETS, gaps=ym.PRESS_GAPS):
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
    if "crawl" in blocks:
        for want in (FORWARD, REVERSE):
            d = gear_name(want)
            first = 40 if want == REVERSE else 0  # straighten, room behind, reverse gear
            for thr in throttles:
                steps.append(Step(f"crawl {d}: throttle {thr:.2f} from standstill (12 s, 6 km/h)", "crawl", first + 14,
                                  lambda w=want, x=thr: crawl_pedal(s, w, x)))
                first = 0
            for kmh in holds:
                steps.append(Step(f"crawl {d}: speed PI holds {kmh:g} km/h for 25 s", "crawl", first + 29,
                                  lambda w=want, k=kmh: crawl_hold(s, w, k)))
                first = 0
            for b in brakes:
                what = "coast" if b == 0 else f"brake {b:.2f}"
                steps.append(Step(f"crawl {d}: {what} from 3 km/h to standstill", "crawl", first + 15,
                                  lambda w=want, x=b: crawl_brake(s, w, x)))
                first = 0
    if "couple" in blocks:
        steps.append(Step("couple: straighten, stop, detach (attach press)", "couple", 30, lambda: couple_setup(s)))
        gap_text = ", ".join(f"{g:+.2f}" for g in gaps)
        for i, off in enumerate(offsets, 1):
            steps.append(Step(f"couple {i}: lateral {off[0]:+.2f} m, angle {off[1]:+.0f} deg, attach at gaps {gap_text} m",
                              "couple", ym.attempt_seconds(gaps), lambda i=i, o=off: couple_attempt(s, i, o, gaps)))
        steps.append(Step("couple: re-attach at offset 0 (always last)", "couple", ym.attempt_seconds(ym.FINAL_GAPS),
                          lambda: couple_final(s, len(offsets) + 1)))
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
    p.add_argument("--blocks", default=",".join(BLOCKS),
                   help=f"comma-separated, from {','.join(ALL_BLOCKS)} (default {','.join(BLOCKS)})")
    p.add_argument("--positions", default="0.25,0.5,0.75,1", help="steering positions of the steady turns (1 = full lock)")
    p.add_argument("--speeds", default="5,10,15", help="km/h of the steady turns")
    p.add_argument("--no-mirror", action="store_true", help="skip the right-hand turns")
    p.add_argument("--rev-straights", type=int, default=3)
    p.add_argument("--rev-steps", default="0.1,-0.1,0.2,-0.2", help="applied steering of the reversing steps")
    p.add_argument("--tag", choices=("keep", "up", "down"), default="keep", help="truck lift axle for the run")
    p.add_argument("--reverse-press", default="", help="comma-separated presses that engage reverse (skips the candidates)")
    p.add_argument("--drive-press", default="", help="comma-separated presses that engage drive")
    p.add_argument("--crawl-throttles", default=",".join(f"{x:g}" for x in ym.CRAWL_THROTTLES), help="crawl: throttle steps")
    p.add_argument("--crawl-holds", default=",".join(f"{x:g}" for x in ym.CRAWL_HOLDS_KMH), help="crawl: held km/h")
    p.add_argument("--crawl-brakes", default=",".join(f"{x:g}" for x in ym.CRAWL_BRAKES), help="crawl: brake steps from 3 km/h")
    p.add_argument("--couple-offsets", default=",".join(f"{y:g}:{a:g}" for y, a in ym.COUPLE_OFFSETS),
                   help="couple: lateral m:angle deg per attempt (left +)")
    p.add_argument("--press-gaps", default=",".join(f"{g:g}" for g in ym.PRESS_GAPS),
                   help="couple: fifth wheel ahead of the kingpin at each attach press, m (not below -0.5)")
    p.add_argument("--list", action="store_true", help="print the steps and their estimated time, then exit (no game)")
    p.add_argument("--view", action="store_true", help="open the progress viewer in a new PowerShell window")
    a = p.parse_args()
    blocks = set(values(a.blocks, str.strip))
    if blocks - set(ALL_BLOCKS):
        p.error(f"unknown blocks {sorted(blocks - set(ALL_BLOCKS))}; known: {','.join(ALL_BLOCKS)}")
    gaps = values(a.press_gaps, float)
    if not gaps or gaps != sorted(gaps, reverse=True) or gaps[-1] < -ym.OVERSHOOT_M:
        p.error(f"--press-gaps must fall and stay above -{ym.OVERSHOOT_M} m")
    args = dict(blocks=blocks, positions=values(a.positions, float), speeds=values(a.speeds, int),
                mirror=() if a.no_mirror else MIRROR, rev_straights=a.rev_straights, rev_effs=values(a.rev_steps, float), tag=a.tag,
                throttles=values(a.crawl_throttles, float), holds=values(a.crawl_holds, float), brakes=values(a.crawl_brakes, float),
                offsets=ym.parse_offsets(a.couple_offsets), gaps=tuple(gaps))
    if a.list:
        steps = plan(None, **args)
        for st in steps:
            print(f"{st.seconds:6.0f} s  {st.group:9s} {st.label}")
        print(f"{len(steps)} steps, about {sum(st.seconds for st in steps) / 60:.0f} min")
        return
    # Not `connected`: that name is the frame test finish() below calls.
    pos, trailer_connected, shifter = read_preflight(sd.Client(timeout=1.0))
    problems = tm.preflight_problems(pos, trailer_connected, shifter, sd.PAD, START_KEEP_M)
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
        if s.detached_ok and s.last and not connected(s.last):
            print("THE TRAILER IS LEFT DETACHED: back up to it and press T before the next run", flush=True)
        print("log", s.out / "frames.jsonl", flush=True)
    sd.execute(s, "all steps finished", view=a.view, focus_first=True, step_lines=True, done_line=True, finish=finish)


if __name__ == "__main__":
    main()
