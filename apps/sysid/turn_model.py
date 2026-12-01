"""Tractor-semitrailer kinematics and the stop rules of turn_test.py (P2-11b).

Shared by turn_test.py (the harness), analyze_turn.py and test_turn.py; nothing here
touches the game.

Conventions are the SDK's (SCS): heading h = euler_rotations[0] * 2*pi, counter-clockwise
seen from above, so a left turn grows it; forward = (-sin h, -cos h) in world (x, z); a
vehicle's local frame has x to the right and z backwards. Steering, wheel angle, yaw rate
and hitch angle are positive to the left; the hitch angle is gamma = psi_truck - psi_trailer
(the LCC's sign, apps/control/matlab/lcc/README.md).

Kinematic model (no tyre slip):
  truck    r = v * tan(delta) / L1      v: signed forward speed of the centreline (< 0 reversing)
  hitch    c metres behind the truck's rear point P (the centreline point without lateral velocity)
  trailer  L2 metres from the kingpin back to the trailer's point without lateral velocity
  d(gamma)/dt = r * (1 + c/L2 * cos(gamma)) - v/L2 * sin(gamma)
Driving forward the hitch angle settles; reversing with straight wheels it grows by a factor
e every L2 metres.
"""
import math

DEG = math.pi / 180
WHEEL_PER_EFF = 0.7087  # front wheel rad per unit of effective steering (docs/29, standstill)
FORWARD, NEUTRAL, REVERSE = 1, 0, -1

# Stop rules (degrees, metres, seconds, km/h)
STEADY_WINDOW_S = 3.0     # the hitch and the steering must hold this long
STEADY_SPAN_DEG = 0.15    # largest hitch change inside the window (0.3 left up to 0.6 deg to go at 5 km/h)
STEADY_EFF_SPAN = 0.03    # largest change of the applied steering inside the window
TURN_MIN_M = 24.0         # about 3 trailer lengths before a turn may count as steady
TURN_MAX_M = 130.0
TURN_MAX_S = 110.0
TURN_HITCH_LIMIT_DEG = 80.0   # a turn without a steady state ends here
MAX_ARTIC_DEG = 100.0         # the maximum-articulation step ends here at the latest
PLATEAU_S, PLATEAU_RISE_DEG, PLATEAU_MOVE_M = 4.0, 0.3, 1.0
REV_STRAIGHT_LIMIT_DEG = 15.0
REV_STRAIGHT_MAX_M = 50.0
REV_STEP_LIMIT_DEG = 25.0     # brake here so the hitch stays below 30 deg
REV_STEP_MAX_M = 25.0
REV_MAX_S = 70.0              # 50 m at 3 km/h take 60 s
REV_HARD_DEG = 35.0           # any reversing phase past this stops the run
FORWARD_HARD_DEG = 110.0      # any other phase past this stops the run
SPEED_CAP_KMH = 22.0
WRONG_WAY_MPS = 0.5           # moving against the gear's direction this fast stops the run

REVERSE_PHASES = ("rev_", "creep:R", "creep_hold:R", "crawl:R", "couple:rev", "couple:near", "couple:press")
FORWARD_PHASES = ("straighten", "settle:", "turn:", "max_artic:", "scurve", "creep:D", "launch", "crawl:D", "couple:out")


# ---- poses -------------------------------------------------------------------------------

def heading(rot):
    return rot[0] * 2 * math.pi


def right_vec(h):
    return math.cos(h), -math.sin(h)


def back_vec(h):
    return math.sin(h), math.cos(h)


def local_to_world(x0, z0, h, x, z):
    """World (x, z) of the local point (x right, z back) of a body at (x0, z0) with heading h."""
    rx, rz = right_vec(h)
    bx, bz = back_vec(h)
    return x0 + x * rx + z * bx, z0 + x * rz + z * bz


def trailer_placement(r):
    """The first trailer's placement while it is connected (the core also reports a parked one)."""
    x = r.get("x") or {}
    return x.get("trailer.0.world.placement") if x.get("trailer.0.connected") is True else None


def hitch_angle(r):
    """psi_truck - psi_trailer in rad (left +), None without a connected trailer."""
    if r.get("hitch") is not None:
        return r["hitch"]
    tp = trailer_placement(r)
    if not tp or not r.get("rot"):
        return None
    return math.remainder((r["rot"][0] - tp["euler_rotations"][0]) * 2 * math.pi, 2 * math.pi)


def signed_speed(r):
    """Forward speed in m/s, negative reversing (the local velocity's z points backwards)."""
    v = r.get("v_lin")
    if v:
        return -v[2]
    return r.get("speed") or 0.0


def gear_dir(r):
    """+1 drive, -1 reverse, 0 neutral, None unknown. At standstill the game may put the engine
    gear to 0 and keep the selected gear in the displayed gear."""
    g, shown = r.get("gear"), r.get("gear_shown")
    if g is None:
        return None
    if g:
        return 1 if g > 0 else -1
    if shown:
        return 1 if shown > 0 else -1
    return 0


def equivalent_angle(a, b):
    """Bicycle-model wheel angle (rad) of the two front wheels: the harmonic mean of their
    tangents, which an Ackermann pair turns into the angle of the axle's centre."""
    ta, tb = math.tan(a), math.tan(b)
    if ta * tb <= 0:
        return math.atan((ta + tb) / 2)
    return math.atan(2 * ta * tb / (ta + tb))


# ---- model --------------------------------------------------------------------------------

def gamma_rate(g, r, v, c, L2):
    return r * (1 + c / L2 * math.cos(g)) - v / L2 * math.sin(g)


def steady_hitch(kappa, c, L2):
    """Steady hitch angle (rad) for path curvature kappa (1/m, left +) of the truck's rear point
    driving forward, None when the circle is too tight for one (the angle keeps growing):
    sin(g) - kappa*c*cos(g) = kappa*L2."""
    A = math.hypot(1.0, kappa * c)
    s = kappa * L2 / A
    if abs(s) > 1:
        return None
    return math.atan(kappa * c) + math.asin(s)


def simulate_hitch(t, v, r, g0, c, L2, max_dt=0.5):
    """Hitch angle over the samples t (s) for the measured v (m/s) and r (rad/s), Heun steps;
    a gap longer than max_dt keeps the angle."""
    out = [g0]
    g = g0
    for i in range(len(t) - 1):
        dt = t[i + 1] - t[i]
        if 0 < dt <= max_dt:
            k1 = gamma_rate(g, r[i], v[i], c, L2)
            k2 = gamma_rate(g + dt * k1, r[i + 1], v[i + 1], c, L2)
            g += dt * (k1 + k2) / 2
        out.append(g)
    return out


# ---- stop rules ---------------------------------------------------------------------------

def is_steady(window, window_s=STEADY_WINDOW_S, span_deg=STEADY_SPAN_DEG, eff_span=STEADY_EFF_SPAN):
    """window: [(t_s, hitch_rad, eff)], oldest first, the last window_s seconds of a turn.
    Steady when it covers the window and neither the hitch nor the steering moved."""
    if len(window) < 10 or window[-1][0] - window[0][0] < 0.9 * window_s:
        return False
    hs = [w[1] for w in window]
    es = [w[2] for w in window]
    return max(hs) - min(hs) <= span_deg * DEG and max(es) - min(es) <= eff_span


def turn_stop(window, distance_m, elapsed_s, hitch):
    """Why a forward turn ends now, None to go on."""
    if hitch is not None and abs(hitch) >= TURN_HITCH_LIMIT_DEG * DEG:
        return "hitch limit"
    if distance_m >= TURN_MIN_M and is_steady(window):
        return "steady"
    if distance_m >= TURN_MAX_M:
        return "distance"
    if elapsed_s >= TURN_MAX_S:
        return "time"
    return None


def plateau(window, seconds=PLATEAU_S, rise_deg=PLATEAU_RISE_DEG, move_m=PLATEAU_MOVE_M):
    """window: [(t_s, |hitch| rad, distance_m)], oldest first. True when the hitch rose less than
    rise_deg over the last `seconds` while the truck moved at least move_m (the trailer meets
    the cab or the joint's end)."""
    if len(window) < 2 or window[-1][0] - window[0][0] < 0.9 * seconds:
        return False
    rise = window[-1][1] - min(w[1] for w in window)
    return rise < rise_deg * DEG and window[-1][2] - window[0][2] >= move_m


def max_artic_stop(window, distance_m, elapsed_s, hitch):
    if hitch is not None and abs(hitch) >= MAX_ARTIC_DEG * DEG:
        return "hitch limit"
    if hitch is not None and abs(hitch) > 30 * DEG and plateau(window):
        return "plateau"
    if distance_m >= 60.0:
        return "distance"
    if elapsed_s >= 120.0:
        return "time"
    return None


def rev_stop(hitch, distance_m, elapsed_s, limit_deg, max_m, max_s=REV_MAX_S):
    """Why a reversing step ends now, None to go on."""
    if hitch is not None and abs(hitch) >= limit_deg * DEG:
        return "hitch limit"
    if distance_m >= max_m:
        return "distance"
    if elapsed_s >= max_s:
        return "time"
    return None


def frame_problem(r, phase, detached_ok=False):
    """A reason to stop the whole run on this frame, None when it may go on. detached_ok: the
    couple block detaches the trailer on purpose."""
    if phase in ("init", "stop"):
        return None
    x = r.get("x") or {}
    if x.get("trailer.0.connected") is False and not detached_ok:
        return "trailer disconnected"
    v = signed_speed(r)
    if abs(v) * 3.6 > SPEED_CAP_KMH:
        return f"speed {abs(v) * 3.6:.0f} km/h above the {SPEED_CAP_KMH:.0f} km/h cap"
    reversing = phase.startswith(REVERSE_PHASES)
    g = hitch_angle(r)
    limit = REV_HARD_DEG if reversing else FORWARD_HARD_DEG
    if g is not None and abs(g) > limit * DEG:
        return f"hitch {math.degrees(g):+.0f} deg past {limit:.0f} deg in {phase}"
    if reversing and v > WRONG_WAY_MPS:
        return f"moving forward at {v * 3.6:.1f} km/h in {phase}"
    forward = phase.startswith(FORWARD_PHASES)
    if forward and v < -WRONG_WAY_MPS:
        return f"moving backwards at {-v * 3.6:.1f} km/h in {phase}"
    # Moving, the engine gear shows what is engaged (standing it stays 0).
    gear = r.get("gear")
    if gear and abs(v) > 0.3 and ((reversing and gear > 0) or (forward and gear < 0)):
        return f"engine gear {gear} while {'reversing' if reversing else 'driving forward'} in {phase}"
    return None


# ---- gears and preflight ------------------------------------------------------------------

# Core press sequences per SDK controls shifter.type, tried in order until the gear direction
# shows. "automatic" covers the game's automatic and its smart-sequential option. Measured in the
# game for automatic (2026-12-01, standing, loader 0.50.1): gearreverse selects R (displayed -1),
# geardown in R keeps R, gearup goes R -> N (0) -> D (2, the start gear); reverse and drive change
# nothing. While standing the engine gear stays 0, so the displayed gear tells the selection.
GEAR_PRESSES = {
    "automatic": {REVERSE: [["gearreverse"], ["gearreverse"]],
                  FORWARD: [["gearup"], ["gearup"], ["geardrive"]]},
    "manual": {REVERSE: [["gearreverse"], ["reverse"], ["gear0", "geardown"]],
               FORWARD: [["geardrive"], ["drive"], ["gear0", "gearup"]]},
}
UNSUPPORTED_SHIFTERS = ("arcade", "hshifter")


def gear_candidates(shifter, want, override=None):
    """Press sequences to try for the gear direction `want`; `override` (one sequence) wins."""
    if override:
        return [list(override)]
    if shifter in UNSUPPORTED_SHIFTERS:
        return []
    return [list(seq) for seq in GEAR_PRESSES.get(shifter, GEAR_PRESSES["automatic"])[want]]


def on_pad(pos, pad, keep_m):
    """True when (x, z) lies on the pad (x0, z0, x1, z1) at least keep_m from its edge."""
    x, z = pos[0], pos[-1]
    return min(x - pad[0], pad[2] - x, z - pad[1], pad[3] - z) >= keep_m


def preflight_problems(pos, connected, shifter, pad, keep_m):
    """What stops the run before it claims the game (pos: SCS (x, y, z) or None)."""
    problems = []
    if pos is None:
        problems.append("no truck placement (is the game on the driving screen?)")
    elif not on_pad(pos, pad, keep_m):
        cx, cz = (pad[0] + pad[2]) / 2, (pad[1] + pad[3]) / 2
        problems.append(f"truck at x={pos[0]:.0f} z={pos[-1]:.0f} is not on the test pad (centre {cx:.0f}, {cz:.0f}, "
                        f"{(pad[2] - pad[0]) / 1000:.1f} x {(pad[3] - pad[1]) / 1000:.1f} km, at least {keep_m:.0f} m "
                        f"inside its edge): move it there first (bridge/testground_map/README.md)")
    if connected is not True:
        problems.append("no trailer connected (trailer.0.connected)")
    if shifter in UNSUPPORTED_SHIFTERS:
        problems.append(f"shifter.type {shifter} is not supported: set the gearbox to automatic (or sequential)")
    return problems


# ---- configuration ------------------------------------------------------------------------

def _attributes(config):
    out = {}
    for a in (config or {}).get("attributes", []):
        out.setdefault(a["name"], {})[a.get("index")] = a["value"]
    return out


class TrailerGeometry:
    """The first trailer from the SDK configs ("trailer.0", else "trailer"): kingpin and wheels in
    the trailer's local frame (z backwards, metres)."""

    def __init__(self, configs):
        cfg = (configs or {}).get("trailer.0") or (configs or {}).get("trailer") or {}
        attrs = _attributes(cfg)
        hook = (attrs.get("hook.position") or {}).get(None)
        self.kingpin_z = hook[2] if hook else None
        self.id = (attrs.get("id") or {}).get(None)
        pos = attrs.get("wheel.position") or {}
        lift = attrs.get("wheel.liftable") or {}
        self.wheels = {i: {"z": p[2], "liftable": bool(lift.get(i))} for i, p in pos.items()}
        self.axles = sorted({w["z"] for w in self.wheels.values()})

    def liftable(self):
        return sorted(i for i, w in self.wheels.items() if w["liftable"])

    def axle_z(self, grounded=None):
        """Mean z of the axles on the ground (all of them without on_ground flags)."""
        zs = sorted({w["z"] for i, w in self.wheels.items() if grounded is None or grounded.get(i, True)})
        return sum(zs) / len(zs) if zs else None

    def channels(self):
        return [f"trailer.0.wheel.{k}[{i}]" for i in sorted(self.wheels) for k in ("on_ground", "lift")]


def truck_hook_z(truck_config):
    hook = (_attributes(truck_config).get("hook.position") or {}).get(None)
    return hook[2] if hook else None


def turn_grid(positions, speeds, max_kmh=lambda eff: 15 if eff <= 0.5 else 10 if eff <= 0.75 else 5):
    """(steering position, km/h) pairs, large steering only at low speed."""
    return [(p, k) for p in positions for k in speeds if k <= max_kmh(abs(p))]
