"""Low-speed pedal response and trailer coupling (P2-11c): the geometry, controllers and stop
rules of turn_test.py's crawl and couple blocks. Shared by turn_test.py, analyze_yard.py and
test_yard.py; nothing here touches the game.

Conventions are turn_model's (SCS): heading h = euler_rotations[0] * 2*pi, counter-clockwise
seen from above; forward = (-sin h, -cos h) in world (x, z); a body's local x points right and
z backwards. Lateral offsets, angles and steering are positive to the left.

Relative pose of the truck's fifth wheel to the parked trailer's kingpin, in the trailer frame:
  lateral  the fifth wheel left of the trailer's centreline (m)
  gap      the fifth wheel ahead of the kingpin along the trailer (m); a reversing truck comes
           from + and passes under the kingpin at 0
  angle    truck heading - trailer heading (rad, the hitch angle's sign)
  height   fifth wheel height - kingpin height (m; vehicle pitch and roll left out)
"""
import math

from turn_model import DEG, back_vec, local_to_world, right_vec

# Measured on the reference rig (docs/29, turn-20261201-182135: tag axle up, empty box trailer).
L1_0, L1_K = 3.126, 0.276      # truck: L1(delta) = L1_0 + L1_K * delta^2 (delta: wheel angle, rad)
HITCH_C, TRAILER_L2 = 0.513, 7.937
WHEEL_PER_EFF = 0.7087

# ---- crawl ----------------------------------------------------------------------------------
CRAWL_THROTTLES = (0.05, 0.1, 0.15, 0.2, 0.3)
CRAWL_HOLDS_KMH = (1, 2, 3)
CRAWL_BRAKES = (0.0, 0.1, 0.2, 0.3)       # 0: coasting from 3 km/h
CRAWL_REST_S = 1.0                         # standing with the brake before each step
PEDAL_STEP_S, PEDAL_CAP_KMH, PEDAL_MAX_M = 12.0, 6.0, 15.0
HOLD_S, HOLD_MAX_M = 25.0, 20.0
PRE_KMH, PRE_MAX_S, PRE_BAND_KMH, PRE_STEADY_S, PRE_MIN_KMH = 3.0, 12.0, 0.4, 1.5, 1.5
BRAKE_MAX_S = 12.0
STOPPED_MPS, STOPPED_S = 0.05, 0.5
CRAWL_REV_HITCH_DEG = 12.0   # a reversing crawl step ends here
CRAWL_REV_START_DEG = 4.0    # straighten again before a reversing step past this
CRAWL_ROOM_M = 60.0          # straight ahead (D) or behind (R) a crawl step needs
CRAWL_REV_BLOCK_M = 150.0    # behind the truck when the reversing steps start

# ---- couple ---------------------------------------------------------------------------------
COUPLE_OFFSETS = ((0.0, 0.0), (0.3, 0.0), (0.6, 0.0), (0.0, 5.0), (0.0, 10.0), (0.3, 5.0), (0.6, 10.0))  # (m, deg)
PRESS_GAPS = (3.0, 2.0, 1.2, 0.6, 0.2, -0.25)   # fifth wheel ahead of the kingpin at each attach press (m)
FINAL_GAPS = (1.2, 0.6, 0.2, 0.0, -0.25)
FINAL_TRIES = 2
PULL_OUT_M = 16.0            # the fifth wheel this far ahead of the line's end before reversing
PULL_OUT_EXTRA_M = 10.0      # further when not yet on the line
OUT_LINE_M, OUT_HEADING_DEG = 0.15, 1.5
OUT_KMH, APPROACH_KMH, NEAR_KMH = 3.0, 2.0, 1.0
NEAR_M = 0.6                 # NEAR_KMH from this far before a press
PRESS_MARGIN_M = 0.05        # braking from NEAR_KMH stops a few centimetres later
OVERSHOOT_M = 0.5            # the attempt ends when the fifth wheel passes the kingpin by more
LINE_LOST_M = 1.5            # ... or when the truck is this far off its line
COUPLE_CAP_KMH = 6.0         # the run stops above this in the couple block
ATTACH_WAIT_S, DETACH_WAIT_S, CONNECTED_SETTLE_S = 2.5, 10.0, 1.0  # detaching lowers the legs first: 3-6 s in game 1.62
OUT_MAX_S, APPROACH_MAX_S = 90.0, 150.0
LIVE_TRUST_M = 3.0           # a detached trailer's reported placement is used within this of where it was left
LINE_DIST_M = 3.0            # distance constant of the line following (critically damped)
KAPPA_MAX = 0.12             # 1/m, an 8.3 m radius


# ---- poses ----------------------------------------------------------------------------------

def placement_pose(pl):
    """(x, y, z, heading) of an SDK placement, None without one."""
    if not pl:
        return None
    p, e = pl["position_m"], pl["euler_rotations"]
    return (p[0], p[1], p[2], e[0] * 2 * math.pi)


def truck_pose(r):
    """(x, y, z, heading) of a sysid frame's truck, None without a placement."""
    if not r.get("pos") or not r.get("rot"):
        return None
    return (r["pos"][0], r["pos"][1], r["pos"][2], r["rot"][0] * 2 * math.pi)


def pose_distance(a, b):
    return math.hypot(a[0] - b[0], a[2] - b[2])


def hook_of(config):
    """hook.position (x, y, z) of an SDK truck or trailer configuration, None without one."""
    for a in (config or {}).get("attributes", []):
        if a["name"] == "hook.position" and a.get("index") is None:
            return tuple(a["value"])
    return None


def trailer_config(configs):
    return (configs or {}).get("trailer.0") or (configs or {}).get("trailer") or {}


def world_point(pose, local):
    """World (x, y, z) of a body's local point (x right, y up, z back); pitch and roll left out."""
    x, z = local_to_world(pose[0], pose[2], pose[3], local[0], local[2])
    return x, pose[1] + local[1], z


def relative(truck, trailer, fifth_wheel, kingpin):
    """The fifth wheel's pose relative to the kingpin in the trailer frame (module docstring)."""
    fw, kp = world_point(truck, fifth_wheel), world_point(trailer, kingpin)
    dx, dz = fw[0] - kp[0], fw[2] - kp[2]
    rx, rz = right_vec(trailer[3])
    bx, bz = back_vec(trailer[3])
    return {"lateral": -(dx * rx + dz * rz), "gap": -(dx * bx + dz * bz),
            "angle": math.remainder(truck[3] - trailer[3], 2 * math.pi), "height": fw[1] - kp[1],
            "distance": math.hypot(dx, dz)}


# ---- the approach line and its following ---------------------------------------------------

def approach_line(trailer, kingpin, lateral, angle):
    """(x, z, heading): where the fifth wheel ends (`lateral` m left of the kingpin) and the truck
    heading along the straight line it reverses on (`angle` rad left of the trailer)."""
    x, z = local_to_world(trailer[0], trailer[2], trailer[3], kingpin[0] - lateral, kingpin[2])
    return x, z, math.remainder(trailer[3] + angle, 2 * math.pi)


def line_errors(line, x, z, h):
    """(left offset of the point (x, z) from the line, heading h minus the line's heading,
    distance of the point ahead of the line's end along the line)."""
    lx, lz, lh = line
    rx, rz = right_vec(lh)
    dx, dz = x - lx, z - lz
    return -(dx * rx + dz * rz), math.remainder(h - lh, 2 * math.pi), -(dx * math.sin(lh) + dz * math.cos(lh))


def line_steer(e, dpsi, forward, L1=L1_0, ell=LINE_DIST_M, kappa_max=KAPPA_MAX):
    """Applied steering that brings the truck's rear no-slip point onto a straight line, driving
    forward or reversing (no trailer). Per distance s: forward e' = dpsi, dpsi' = kappa; reversing
    e' = -dpsi, dpsi' = -kappa. kappa = -e/ell^2 -/+ 2*dpsi/ell makes e'' + 2e'/ell + e/ell^2 = 0."""
    k1, k2 = 1 / ell ** 2, 2 / ell
    kappa = -k1 * e - k2 * dpsi if forward else -k1 * e + k2 * dpsi
    kappa = max(-kappa_max, min(kappa_max, kappa))
    return max(-1.0, min(1.0, math.atan(L1 * kappa) / WHEEL_PER_EFF))


def reverse_trailer_steer(hitch, trailer_err, L1=L1_0, c=HITCH_C, L2=TRAILER_L2, lam=1 / 3.0, mu=1 / 12.0, ref_max=6 * DEG):
    """Applied steering that reverses a semitrailer straight: the hitch angle follows
    g_ref = mu*L2*(trailer heading error) (bounded) and decays toward it by e every 1/lam metres.
    Reversing at v < 0, d(gamma)/ds = -(tan(delta)/L1)(1 + c/L2) + gamma/L2, so
    tan(delta) = L1*(1/L2 + lam)/(1 + c/L2) * (gamma - g_ref) plus the steering that holds g_ref;
    the trailer heading then turns by -g_ref/(L2 + c) per metre."""
    g_ref = max(-ref_max, min(ref_max, mu * L2 * trailer_err))
    hold = math.atan(L1 * math.sin(g_ref) / (L2 + c * math.cos(g_ref)))
    gain = L1 * (1 / L2 + lam) / (1 + c / L2)
    return max(-1.0, min(1.0, (hold + gain * (hitch - g_ref)) / WHEEL_PER_EFF))


class CrawlSpeed:
    """Speed (1-3 km/h) of a truck whose automatic has no creep. Standing, the throttle ramps up
    from `start` (0.9 x the throttle that last moved it) at `rate` per second until the truck
    moves (`breakaway` keeps that throttle). Moving, a PI on the speed around 0.9 x breakaway with
    the throttle rising at most `slew` per second; more than `over` m/s too fast, throttle 0 and a
    light brake. Slow gains on purpose: the throttle reaches the wheels late and the gain from
    throttle to acceleration is not known. The speed and the target are magnitudes (m/s), for
    either gear."""

    def __init__(self, start=0.08, rate=0.05, cap=0.45, kp=0.25, ki=0.1, slew=0.1, moving=0.05, over=0.2, response_s=0.6):
        self.start, self.rate, self.cap, self.kp, self.ki, self.slew = start, rate, cap, kp, ki, slew
        self.moving, self.over, self.response_s = moving, over, response_s
        self.breakaway = None
        self.reset()

    def reset(self):
        self.starting, self.ramp, self.integ, self.still, self.last = True, None, 0.0, 0.0, 0.0

    def update(self, speed, target, dt):
        if target <= 0.01:
            self.reset()
            return 0.0, 0.5
        self.still = self.still + dt if speed < 0.03 else 0.0
        if not self.starting and self.still > 0.8:  # stalled under the PI
            self.starting, self.ramp = True, None
        if self.starting:
            if speed < self.moving:
                if self.ramp is None:
                    self.ramp = self.start if self.breakaway is None else max(self.start, 0.9 * self.breakaway)
                else:
                    self.ramp = min(self.cap, self.ramp + self.rate * dt)
                self.last = self.ramp
                return self.ramp, 0.0
            if self.ramp is not None:  # the ramp kept rising while the throttle took effect
                seen = max(self.start, self.ramp - self.rate * self.response_s)
                self.breakaway = seen if self.breakaway is None else 0.5 * (self.breakaway + seen)
            self.starting, self.ramp, self.integ = False, None, 0.0
        e = target - speed
        ff = 0.85 * (self.breakaway or 0.0)
        if e < -self.over:
            self.last = ff
            return 0.0, min(0.3, 0.05 + 0.5 * (-e - self.over))
        u = ff + self.kp * e + self.integ
        if 0.0 < u < self.cap:
            self.integ = max(-0.15, min(0.15, self.integ + self.ki * e * dt))
        u = max(0.0, min(self.cap, u, self.last + self.slew * dt))
        self.last = u
        return u, 0.0


# ---- stop rules -----------------------------------------------------------------------------

def pedal_stop(speed, dist, elapsed, hitch, reversing):
    """Why a pedal step ends now (speed: magnitude, m/s), None to go on."""
    if speed * 3.6 >= PEDAL_CAP_KMH:
        return "speed cap"
    if reversing and hitch is not None and abs(hitch) >= CRAWL_REV_HITCH_DEG * DEG:
        return "hitch limit"
    if dist >= PEDAL_MAX_M:
        return "distance"
    return "time" if elapsed >= PEDAL_STEP_S else None


def hold_stop(dist, elapsed, hitch, reversing):
    if reversing and hitch is not None and abs(hitch) >= CRAWL_REV_HITCH_DEG * DEG:
        return "hitch limit"
    if dist >= HOLD_MAX_M:
        return "distance"
    return "time" if elapsed >= HOLD_S else None


def pre_stop(speed, elapsed, hitch, reversing, state):
    """The run-up to a brake step: steady at PRE_KMH for PRE_STEADY_S (state keeps since when)."""
    if reversing and hitch is not None and abs(hitch) >= CRAWL_REV_HITCH_DEG * DEG:
        return "hitch limit"
    if abs(speed * 3.6 - PRE_KMH) <= PRE_BAND_KMH:
        state["since"] = elapsed if state.get("since") is None else state["since"]
        if elapsed - state["since"] >= PRE_STEADY_S:
            return "steady"
    else:
        state["since"] = None
    return "time" if elapsed >= PRE_MAX_S else None


def brake_stop(speed, elapsed, state):
    """A brake step ends STOPPED_S after the truck stands (state keeps since when)."""
    if speed < STOPPED_MPS:
        state["since"] = elapsed if state.get("since") is None else state["since"]
        if elapsed - state["since"] >= STOPPED_S:
            return "stopped"
    else:
        state["since"] = None
    return "time" if elapsed >= BRAKE_MAX_S else None


# ---- plan -----------------------------------------------------------------------------------

def parse_offsets(text):
    """'0:0,0.3:5' -> ((0.0, 0.0), (0.3, 5.0)): lateral m and angle deg per attempt."""
    out = []
    for item in text.split(","):
        if item.strip():
            lateral, _, angle = item.partition(":")
            out.append((float(lateral), float(angle or 0)))
    return tuple(out)


def attempt_seconds(gaps):
    """Detach, pull out, both gear changes and the presses (all failing) of one attempt; the fake
    game of test_yard takes 85 s for the default gaps."""
    approach = max(0.0, PULL_OUT_M - gaps[0] - NEAR_M) / (APPROACH_KMH / 3.6)
    near = (NEAR_M + gaps[0] - gaps[-1]) / (NEAR_KMH / 3.6)
    out = PULL_OUT_M / (OUT_KMH / 3.6) + 4
    return 3 + out + 2 * 3 + approach + near + len(gaps) * (1.0 + ATTACH_WAIT_S)
