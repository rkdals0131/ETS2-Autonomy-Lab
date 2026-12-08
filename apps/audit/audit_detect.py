"""The audit's detectors (apps/audit): pure functions over the arrays of audit_bag.py and the parsed
launcher logs (audit_lib.py). Each returns anomalies (dicts, see anomaly()); disengagement() also
estimates why the assistance turned off. The thresholds are TH below, with their grounds in
README.md.

Severity: 1 collision / disengagement cause, 2 safety, 3 comfort, 4 data / software.
"""
import json
import math
import re

import numpy as np

import audit_lib as al

SEVERITY = {1: "충돌·개입", 2: "안전", 3: "편안함", 4: "자료·소프트웨어", 5: "참고(이상 아님)"}

# Thresholds (README.md "기준값" gives the grounds).
TH = {
    "collision_decel": 4.0,        # m/s^2 along the motion with the brake under collision_brake
    "collision_brake": 0.2,        # applied brake (driver + command)
    "blocked_throttle": 0.5,       # applied throttle while standing
    "blocked_s": 2.0,
    "reverse_mps": 0.5,
    "reverse_s": 1.0,
    "near_gap_m": 0.3,             # GT box gap
    "contact_rel_mps": 0.3,        # relative speed that makes an overlap a contact (else: both standing)
    "lcc_offset_m": 0.5,           # LCC tracking error (offset less the merge reference)
    "lcc_heading_rad": 0.1,
    "lcc_error_s": 0.5,
    "offset_jump_m": 0.3,          # between two assist samples while LCC steers
    "steer_sat": 0.95,
    "steer_sat_s": 0.3,
    "lat_accel_mps2": 3.0,
    "lat_accel_s": 0.5,
    "hitch_deg": 60.0,             # tractor-trailer angle while moving forward
    "overspeed_tol": 0.09,         # drive_speed's speed_limit_tolerance
    "overspeed_margin_mps": 0.5,   # beyond the limit x (1 + tol)
    "overspeed_s": 3.0,
    "overspeed_safety_kmh": 10.0,  # over the limit by more: safety
    "comfort_decel": 2.5,          # the planner's stop deceleration limit
    "comfort_decel_s": 0.3,
    "comfort_accel": 1.2,          # ACC comfort 0.8 m/s^2 plus margin
    "comfort_accel_s": 1.0,
    "driver_decel": 4.0,           # the driver's own braking and turns: only beyond these
    "driver_lat_accel_mps2": 4.0,
    "ttc_s": 2.0,                  # the ACC MPC's EMERGENCY threshold (acc_controller_params ttc_on)
    "time_gap_s": 0.65,            # half the ACC time gap (1.3 s)
    "gap_min_s": 1.0,
    "acc_speed_err_mps": 3.0,
    "acc_speed_err_s": 5.0,
    "stop_decel": 2.5,             # signal_stop.hpp amber/unknown decel, behavior's stop limit
    "unexplained_stop_s": 3.0,
    "flap_short_s": 2.0,
    "flap_again_s": 3.0,
    "topic_gap_factor": 5.0,
    "topic_gap_min_s": 0.25,
    "record_gap_s": 0.5,
    "state_age_ms": 100.0,
    "lane_end_decel": 1.5,         # drive_speed's stopping_deceleration_mps2
    "divergence_m": 3.0,           # truck off the lane it had: more than half a 4.5 m lane plus margin
    "brake_full_decel": 10.0,      # m/s^2 a full brake can give at most (tire friction about 1 g)
    "tire_lat_mps2": 10.0,         # lateral acceleration tires can give at most (about 1 g)
    "barrier_ahead_m": 8.0,        # a barrier's point ahead of the front bumper at a collision
    "barrier_behind_m": 3.0,       # ... or this far behind it (semaphores are sampled every 0.5 s)
    "barrier_side_m": 6.0,         # ... and this far to either side (the point is the arm's pivot)
    "lane_swap_before_s": 8.0,     # a lane file change this long before LCC let go of the lane
    "lane_swap_after_s": 2.0,      # ... or this long after
    "lane_far_m": 50.0,            # the lane file this far from the truck: another place's lane
    "path_mismatch_s": 10.0,       # drive on a path the provider does not have for longer (a lane change takes 2-4 s)
    "unknown_stand_s": 10.0,       # standing this long at a stop of unknown state: it held the truck
    "yard_pad_s": 2.0,             # a finding this close to a yard session's ends is the yard's
    "bag_pad_s": 1.0,              # a log event this close to the recording's ends is the recording's
    "damage_step": 5e-6,           # a rise of a hit-only wear (0..1) between two samples
    "damage_gap_s": 1.5,           # rises this close together are one hit
    "self_contact_hitch_deg": 90.0,  # a tractor and trailer hit at this hitch angle or more: the trailer's front against the tractor
    "map_touch_m": 0.3,            # rig outline to a map object footprint: touching (footprints are 0.25 m cells)
    "map_near_m": 1.0,             # a map object this close is a medium candidate
    "map_far_m": 2.5,              # farther map objects are not named
    "map_floor_m": 4.0,            # footprints whose floor is farther from the truck's height are another level
    "damage_before_s": 1.0,        # a hard stop or a box overlap this long after a hit's first rise is the same hit
    "damage_after_s": 2.0,         # ... or this long before it (the wear is published every 0.1 s, the deceleration peaks first)
    "obstacle_cell_m": 4.0,        # unexplained grid cells this close to the obstacle's lane point are the obstacle
    "obstacle_follow_s": 60.0,     # how long after an obstacle stop the truck's body is checked against its place
    "obstacle_beside_m": 2.5,      # the body passing the obstacle's cells within this: beside it
    "obstacle_gt_edge_m": 1.0,     # obstacle cells this close outside a GT vehicle's box are that vehicle
    "obstacle_link_s": 3.0,       # a takeover this long after an obstacle stop ended is still its takeover
    "route_on_m": 30.0,            # the truck this close to the game route's polyline (straight lines between its nodes) is on it
    "goal_moved_m": 50.0,          # a new revision whose goal moved more: another destination
}

ACC_MODES = {0: "off", 1: "cruise", 2: "follow", 3: "stop", 4: "hold", 5: "go", 6: "emergency"}
STOP_REASONS = {0: "없음", 1: "신호", 2: "차단기", 3: "목적지", 4: "교차로 양보", 5: "정지 표지판", 6: "장애물"}
# SemaphoreState: kind 2 is a barrier; its states.
BARRIER_KIND = 2
BARRIER_OPEN = 3
BARRIER_STATES = {0: "닫히는 중", 1: "닫힘", 2: "열리는 중", 3: "열림", 4: "모름"}


def anomaly(kind, severity, t0, t1, title, evidence, cause="", confidence="", logs=(), score=0.0, x=math.nan,
            y=math.nan, plot=True, group=None):
    return {"kind": kind, "severity": severity, "t0": float(t0), "t1": float(t1), "title": title, "evidence": evidence,
            "cause": cause, "confidence": confidence, "logs": list(logs), "score": float(score), "x": x, "y": y,
            "plot": plot, "group": group or kind}


class Signals:
    """The recording's arrays (audit_bag.read_bag) with lookups."""

    def __init__(self, data):
        self.d = data
        self.meta = json.loads(str(data["meta"])) if "meta" in data else {}
        self._accel = None

    def has(self, g):
        k = f"{g}/t"
        return k in self.d and len(self.d[k]) > 0

    def t(self, g):
        return self.d.get(f"{g}/t", np.zeros(0))

    def f(self, g, field, default=None):
        k = f"{g}/{field}"
        if k in self.d:
            return self.d[k]
        if default is not None:
            return np.full(len(self.t(g)), default)
        raise KeyError(k)

    def at(self, g, field, t, stale=0.5, default=math.nan):
        if not self.has(g) or f"{g}/{field}" not in self.d:
            return default
        return al.last_at(self.t(g), self.d[f"{g}/{field}"], t, stale, default)

    def many(self, g, field, times, stale=0.5, default=math.nan):
        if not self.has(g) or f"{g}/{field}" not in self.d:
            return np.full(len(times), default, dtype=float)
        return al.last_at_many(self.t(g), self.d[f"{g}/{field}"], times, stale, default)

    def window(self, g, t0, t1):
        tt = self.t(g)
        return int(np.searchsorted(tt, t0)), int(np.searchsorted(tt, t1, side="right"))

    def ragged(self, g, i, fields):
        off = self.d[f"{g}/off"]
        a, b = off[i], off[i + 1]
        return {f: self.d[f"{g}/{f}"][a:b] for f in fields if f"{g}/{f}" in self.d}

    def ragged_index(self, g, t, stale=1.0):
        tt = self.t(g)
        if not len(tt):
            return None
        i = int(np.searchsorted(tt, t, side="right")) - 1
        if i < 0 or t - tt[i] > stale:
            return None
        return i

    @property
    def start(self):
        if self.meta.get("start_ns"):
            return self.meta["start_ns"] / 1e9
        return float(self.t("vehicle")[0]) if self.has("vehicle") else 0.0

    @property
    def end(self):
        if self.meta.get("end_ns"):
            return self.meta["end_ns"] / 1e9
        return float(self.t("vehicle")[-1]) if self.has("vehicle") else 0.0

    def accel(self):
        """(t, |v|, acceleration along the motion) of the vehicle state."""
        if self._accel is None:
            if not self.has("vehicle"):
                self._accel = (np.zeros(0), np.zeros(0), np.zeros(0))
            else:
                t = self.t("vehicle")
                v = self.f("vehicle", "speed")
                sim = self.f("vehicle", "sim_us") / 1e6 if "vehicle/sim_us" in self.d else t
                self._accel = (t, v, al.motion_accel(sim, v))
        return self._accel

    def armed_at(self, t):
        return bool(self.at("drive", "armed", t, 0.5, False))

    def pose_at(self, t, stale=0.5):
        if not self.has("pose"):
            return math.nan, math.nan, math.nan
        return (self.at("pose", "x", t, stale), self.at("pose", "y", t, stale), self.at("pose", "yaw", t, stale))


class Logs:
    """The launcher's logs of a drive, parsed (missing ones empty)."""

    def __init__(self, drive=None, follow=None, planner=None, disengage=None, relay=None, param=None, raw=None):
        self.drive = drive or {"armed": [], "yard_armed": [], "disengaged": [], "status": [], "events": []}
        self.drive.setdefault("yard_armed", [])
        self.follow = follow or {"status": [], "prefabs": [], "ends": [], "routes": [], "no_curves": [],
                                 "route_ahead": [], "closed": [], "other": []}
        self.planner = planner or {"decisions": [], "stops": [], "policy_errors": [], "start": "", "other": []}
        self.planner.setdefault("stops", [])
        self.disengage = disengage or []
        self.relay = relay or {"status": [], "other": []}
        self.param = param or []
        self.raw = raw or {}

    def lines(self, t0, t1, sources=("drive", "follow", "planner"), match=None, limit=8):
        """Raw log lines in [t0, t1] as "source HH:MM:SS.s text", optionally only those matching."""
        out = []
        for src in sources:
            for t, body in self.raw.get(src, []):
                if t0 <= t <= t1 and (match is None or re.search(match, body)):
                    if body.startswith("{") or body.startswith("speed="):
                        continue
                    out.append((t, f"{src}.log {al.clock_text(t, 3)} {body[:220]}"))
        out.sort()
        return [s for _, s in out[:limit]]


# ---- helpers ----------------------------------------------------------------------------------

def _fmt(v, digits=1):
    return "-" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.{digits}f}"


def _uid(v):
    try:
        return f"{int(v):x}"
    except (TypeError, ValueError, OverflowError):
        return str(v)


def front_s(sig, t):
    """The front bumper's arc length on the lane drive_speed follows at t (provider s): the rear
    reference point's lane_s_m plus front minus (last axle = truck_rear_m + 1)."""
    s = sig.at("assist", "lane_s_m", t, 0.2)
    front = sig.at("assist", "truck_front_m", t, 0.2)
    rear = sig.at("assist", "truck_rear_m", t, 0.2)
    if not (front > 0):
        front, rear = 5.3, -2.5
    return s + front - (rear + 1)


def _armed_mask(sig, times):
    return sig.many("drive", "armed", times, 0.5, 0.0) > 0.5


def _assist_on(sig, times):
    """drive_speed steering or holding the pedals (AssistState lcc_state > 0 or acc_active) at each time."""
    lcc = sig.many("assist", "lcc_state", times, 0.5, 0.0)
    acc = sig.many("assist", "acc_active", times, 0.5, 0.0)
    return (lcc > 0) | (acc > 0.5)


def _paused_mask(sig, times):
    return sig.many("vehicle", "paused", times, 0.5, 0.0) > 0.5


# ---- collisions, contacts, reversing ------------------------------------------------------------

def brake_recent(sig, t, before_s=0.6, after_s=0.1):
    """The largest brake (applied, the vehicle's, the driver's pedal) within [t - before_s, t + after_s]
    for each time: the game's applied brake follows the pedal a few frames late, and the deceleration
    follows the brake."""
    t = np.asarray(t, dtype=float)
    out = np.zeros(len(t))
    for g, field in (("actuation", "brake_applied"), ("vehicle", "brake"), ("drive", "brake_manual")):
        if not sig.has(g) or f"{g}/{field}" not in sig.d:
            continue
        tt = sig.t(g)
        vv = np.nan_to_num(np.asarray(sig.f(g, field), dtype=float))
        if not len(tt):
            continue
        # Sliding maximum by sorted search: the max over each window, via a running max on a grid.
        lo = np.searchsorted(tt, t - before_s)
        hi = np.searchsorted(tt, t + after_s, side="right")
        csum_idx = np.where(vv > 0.02)[0]
        if not len(csum_idx):
            continue
        # For each window, any sample above 0.02? then take the max of those (few, so a loop over hits).
        k = np.searchsorted(csum_idx, lo)
        has = (k < len(csum_idx)) & (csum_idx[np.minimum(k, len(csum_idx) - 1)] < hi)
        for i in np.where(has)[0]:
            out[i] = max(out[i], float(vv[lo[i]:hi[i]].max()))
    return out

def unexplained_decel(decel, brake):
    """Whether a deceleration (m/s^2, positive) is more than the brake explains: over TH collision_decel
    with the brake under collision_brake, or over collision_decel plus the brake's share of
    brake_full_decel."""
    decel, brake = np.asarray(decel, dtype=float), np.asarray(brake, dtype=float)
    return (decel > TH["collision_decel"]) & ((brake < TH["collision_brake"])
                                              | (decel > TH["collision_decel"] + brake * TH["brake_full_decel"]))


def barrier_at(sig, t, history_s=30.0):
    """A barrier not open in front of the bumper at t (SemaphoreState, TH barrier_*): dict prefab_uid,
    number, state, along, side, x, y and changes [(t, before, after)] of its state over history_s up
    to t (the entry within 1 m of it in each sample); None without one."""
    if not sig.has("semaphores"):
        return None
    i = sig.ragged_index("semaphores", t, 1.0)
    x, y, yaw = sig.pose_at(t, 0.5)
    if i is None or not math.isfinite(x):
        return None
    fields = ("prefab_uid", "number", "kind", "x", "y", "state")
    r = sig.ragged("semaphores", i, fields)
    items = [{k: r[k][j] for k in fields} for j in range(len(r["kind"]))]
    front = sig.at("assist", "truck_front_m", t, 1.0)
    front = front if front > 0 else 5.3
    hits = al.barriers_ahead(x, y, yaw, front, items, TH["barrier_ahead_m"], TH["barrier_behind_m"], TH["barrier_side_m"],
                             BARRIER_OPEN, BARRIER_KIND)
    if not hits:
        return None
    b = hits[0]
    a0, a1 = sig.window("semaphores", t - history_s, t)
    times, states = [], []
    for j in range(a0, a1):
        rj = sig.ragged("semaphores", j, ("kind", "x", "y", "state"))
        near = [k for k in range(len(rj["kind"])) if int(rj["kind"][k]) == BARRIER_KIND
                and math.hypot(rj["x"][k] - b["x"], rj["y"][k] - b["y"]) < 1.0]
        if near:
            times.append(float(sig.t("semaphores")[j]))
            states.append(int(rj["state"][near[0]]))
    b["changes"] = al.state_changes(times, states)
    return b


def barrier_words(b):
    """A barrier_at() result as evidence."""
    changes = "; ".join(f"{al.clock_text(t)} {BARRIER_STATES.get(p, p)}({p})→{BARRIER_STATES.get(q, q)}({q})" for t, p, q in b["changes"][-3:])
    return (f"차단기 {_uid(b['prefab_uid'])}:{int(b['number'])}가 앞범퍼 앞 {b['along']:.1f} m·옆 {b['side']:+.1f} m, "
            f"상태 {BARRIER_STATES.get(int(b['state']), int(b['state']))}({int(b['state'])})" + (f"; 상태 변화 {changes}" if changes else ""))


def collisions(sig):
    """Uncommanded hard stops: deceleration along the motion the brake does not explain
    (unexplained_decel: a wall, a vehicle, a barrier). A barrier not open in front of the bumper then
    (barrier_at) is named as the cause."""
    t, v, a = sig.accel()
    if not len(t):
        return []
    brake = brake_recent(sig, t)
    mask = unexplained_decel(-a, brake) & ~_paused_mask(sig, t)
    out = []
    for i0, i1 in al.runs(mask, t, 0.0, 1.0):
        i = i0 + int(np.nanargmin(a[i0:i1 + 1]))
        tb = t[i]
        v_before = float(np.nanmax(np.abs(v[max(0, i0 - 60):i0 + 1]))) if i0 > 0 else float(abs(v[i0]))
        after = np.where((t > t[i0]) & (t < t[i0] + 3) & (np.abs(v) < 0.2))[0]
        stop_s = float(t[after[0]] - t[max(0, i0 - 1)]) if len(after) else math.nan
        thr = sig.at("actuation", "throttle_applied", tb, 0.3)
        armed = sig.armed_at(tb)
        drop = v_before - float(np.nanmin(np.abs(v[i0:i1 + 30])))
        ev = (f"감속 {-a[i]:.1f} m/s² (브레이크 {np.nanmax(brake[i0:i1 + 1]):.2f}, 가속 페달 {_fmt(thr, 2)}), "
              f"{v_before:.1f} m/s → {np.nanmin(np.abs(v[i0:i1 + 30])):.1f} m/s"
              + (f", {stop_s:.2f} s 만에 멈춤" if math.isfinite(stop_s) else "") + f", {'어시스트 켜짐' if armed else '운전자 주행'}")
        braked = float(np.nanmax(brake[i0:i1 + 1]))
        if braked >= TH["collision_brake"]:
            ev += f"; 브레이크 {braked:.2f}로 설명되는 감속 {TH['collision_decel'] + braked * TH['brake_full_decel']:.1f} m/s²를 넘음"
        hard = (math.isfinite(stop_s) and stop_s < 1.0 and v_before > 1.5) or -a[i] > 6.0
        cause = "벽·차량 등과 부딪힘(브레이크로 설명되지 않게 속도가 떨어짐)" if hard else "충돌이나 연석 등"
        conf = "high" if hard else "medium"
        b = barrier_at(sig, t[i0])
        if b is not None:
            ev += "; " + barrier_words(b)
            cause, conf = "닫힌 차단기에 부딪힘(열림이 아닌 차단기가 앞범퍼 앞에 있었음)", "high"
            stop = sig.at("stop", "reason", t[i0], 0.5)
            ev += f"; 그때 planner 정지 지점 {STOP_REASONS.get(int(stop), stop) if math.isfinite(stop) else '없음'}"
        out.append(anomaly("collision", 1 if hard or drop > 2.0 or b is not None else 2, t[i0], t[i1],
                           "충돌 의심(브레이크로 설명되지 않는 급정지)" if hard else "브레이크로 설명되지 않는 급감속",
                           ev, cause, conf, score=-a[i]))
    return out


def blocked(sig):
    """Throttle applied while standing still in gear for TH blocked_s: pushing against something."""
    if not sig.has("actuation") or not sig.has("vehicle"):
        return []
    t = sig.t("actuation")
    thr = sig.f("actuation", "throttle_applied")
    gear = sig.f("actuation", "gear")
    v = sig.many("vehicle", "speed", t, 0.3)
    park = sig.many("powertrain", "parking_brake", t, 1.0, 0.0) > 0.5
    mask = (thr > TH["blocked_throttle"]) & (np.abs(v) < 0.3) & (np.nan_to_num(gear) != 0) & ~park & ~_paused_mask(sig, t)
    out = []
    for i0, i1 in al.runs(mask, t, TH["blocked_s"], 0.3):
        out.append(anomaly("blocked", 2, t[i0], t[i1], "가속 페달을 밟는데 서 있음",
                           f"가속 {np.nanmean(thr[i0:i1 + 1]):.2f}, 속도 < 0.3 m/s가 {t[i1] - t[i0]:.1f} s, 기어 {gear[i0]:.0f}",
                           "무엇인가에 막힘(충돌 뒤 밀기 등)", "medium", score=t[i1] - t[i0]))
    return out


def reversing(sig):
    """Reversing (speed under -TH reverse_mps for TH reverse_s)."""
    if not sig.has("vehicle"):
        return []
    t = sig.t("vehicle")
    v = sig.f("vehicle", "speed")
    mask = np.nan_to_num(v) < -TH["reverse_mps"]
    out = []
    for i0, i1 in al.runs(mask, t, TH["reverse_s"], 0.5):
        armed = _armed_mask(sig, t[i0:i1 + 1])
        x, y = sig.f("pose", "x"), sig.f("pose", "y")
        j0, j1 = sig.window("pose", t[i0], t[i1])
        dist = float(al.path_length(x[j0:j1], y[j0:j1])[-1]) if j1 - j0 > 1 else math.nan
        out.append(anomaly("reverse", 2 if armed.any() else 3, t[i0], t[i1], "후진",
                           f"{t[i1] - t[i0]:.1f} s, 최대 {-np.nanmin(v[i0:i1 + 1]) * 3.6:.1f} km/h, {_fmt(dist)} m"
                           + (f", 어시스트가 켜진 채 {armed.mean() * 100:.0f}%" if armed.any() else ", 운전자"),
                           "운전자가 되돌아감(길을 잘못 들었거나 충돌 뒤)", "medium", score=t[i1] - t[i0]))
    return out


def traffic_contacts(sig, step=1):
    """Overlaps and near passes of the truck's and trailer's outlines (HUD estimate) with GT traffic
    boxes. Returns (anomalies, per-sample nearest gap series (t, gap, id))."""
    if not sig.has("traffic") or not sig.has("pose"):
        return [], (np.zeros(0), np.zeros(0), np.zeros(0, dtype=np.uint64))
    tt = sig.t("traffic")
    ts, gaps, ids, rel = [], [], [], []
    hits = {}
    has_trailer = sig.has("trailer")
    for i in range(0, len(tt), step):
        t = tt[i]
        x, y, yaw = sig.pose_at(t, 0.2)
        if not math.isfinite(x):
            continue
        if sig.at("vehicle", "paused", t, 0.5, 0.0) > 0.5:
            continue
        r = sig.ragged("traffic", i, ("id", "x", "y", "yaw", "speed", "length", "width", "kind", "z", "height"))
        if not len(r["id"]):
            continue
        near = np.hypot(r["x"] - x, r["y"] - y) < 30
        kinds = r["kind"]
        near &= np.array([not k.startswith("train") for k in kinds]) if len(kinds) else near
        if not near.any():
            ts.append(t); gaps.append(math.inf); ids.append(0); rel.append(0.0)
            continue
        front = sig.at("assist", "truck_front_m", t, 1.0)
        if not (front > 0):
            front = al.RIG_FRONT_M
        tyaw = sig.at("trailer", "yaw", t, 0.5) if has_trailer else None
        boxes = al.truck_boxes(x, y, yaw, front, trailer_yaw=tyaw)
        k = np.where(near)[0]
        others = al.box_corners(r["x"][k], r["y"][k], r["yaw"][k], r["length"][k], r["width"][k])
        # Other levels (bridges): box bottom far from the truck's height.
        z = sig.at("pose", "z", t, 0.5)
        level = np.ones(len(k), dtype=bool)
        if math.isfinite(z) and len(r.get("z", [])):
            zz = r["z"][k] - np.nan_to_num(r["height"][k]) / 2
            level = ~(np.isfinite(zz) & (np.abs(zz - z) > 4.0))
        best = math.inf
        best_id = 0
        best_rel = 0.0
        v_ego = sig.at("vehicle", "speed", t, 0.3, 0.0)
        for name, box in boxes:
            g = al.box_gap(box, others)
            g[~level] = math.inf
            for j in np.where(g < TH["near_gap_m"])[0]:
                vid = int(r["id"][k[j]])
                rv = abs(float(v_ego) - float(r["speed"][k[j]]) * math.cos(float(r["yaw"][k[j]]) - yaw))
                moving = abs(v_ego) > 0.3 or abs(r["speed"][k[j]]) > 0.3
                hits.setdefault((vid, name), []).append((t, float(g[j]), rv, moving, str(r["kind"][k[j]]),
                                                         float(r["length"][k[j]]), float(r["x"][k[j]]), float(r["y"][k[j]])))
            if len(g) and g.min() < best:
                best = float(g.min())
                best_id = int(r["id"][k[int(np.argmin(g))]])
        ts.append(t); gaps.append(best); ids.append(best_id); rel.append(best_rel)
    out = []
    for (vid, name), rows in hits.items():
        # Split one vehicle's rows into episodes 1 s apart.
        episodes = []
        for row in rows:
            if episodes and row[0] - episodes[-1][-1][0] <= 1.0:
                episodes[-1].append(row)
            else:
                episodes.append([row])
        for ep in episodes:
            gmin = min(r[1] for r in ep)
            moving = any(r[3] for r in ep)
            rv = max(r[2] for r in ep)
            kind = ep[0][4] or "차량"
            label = {"tractor": "트랙터", "trailer": "트레일러"}[name]
            contact = gmin <= 0.0
            if contact and moving:
                sev, title, conf = 1, f"교통 상자와 겹침({label})", "medium"
            elif contact:
                sev, title, conf = 3, f"교통 상자와 겹침({label}, 둘 다 섬)", "low"
            else:
                sev, title, conf = 2, f"교통 상자에 아주 가까움({label})", "low"
            out.append(anomaly("contact" if contact else "near", sev, ep[0][0], ep[-1][0], title,
                               f"{kind} {vid:x}(길이 {ep[0][5]:.1f} m) 상자 간격 최소 {gmin:.2f} m, 상대 속도 최대 {rv:.1f} m/s, {len(ep)}개 표본",
                               "접촉" if contact and moving else "상자 추정(트럭 앞범퍼·트레일러는 추정치) 오차일 수 있음",
                               conf, score=-gmin + rv, x=ep[0][6], y=ep[0][7]))
    return out, (np.asarray(ts), np.asarray(gaps), np.asarray(ids, dtype=np.uint64))


def hitch(sig):
    """Tractor-trailer angle over TH hitch_deg while moving forward."""
    if not sig.has("trailer") or not sig.has("pose"):
        return []
    t = sig.t("trailer")
    yaw = sig.many("pose", "yaw", t, 0.2)
    ang = np.degrees(np.abs(al.angle_diff(yaw, sig.f("trailer", "yaw"))))
    v = sig.many("vehicle", "speed", t, 0.3)
    mask = (ang > TH["hitch_deg"]) & (v > 0.5)
    out = []
    for i0, i1 in al.runs(mask, t, 0.5, 1.0):
        out.append(anomaly("hitch", 2, t[i0], t[i1], "트레일러 꺾임 큼",
                           f"트랙터·트레일러 각 최대 {np.nanmax(ang[i0:i1 + 1]):.0f}°, 속도 {np.nanmean(v[i0:i1 + 1]):.1f} m/s",
                           "급회전이나 잭나이프 직전", "medium", score=np.nanmax(ang[i0:i1 + 1])))
    return out


# ---- lateral -------------------------------------------------------------------------------------

def lateral(sig):
    """While LCC steers: tracking error (offset/heading less the merge reference) over thresholds, jumps
    of the offset between samples, MPC fallback or bad input, steering saturation; lateral
    acceleration over TH lat_accel_mps2; LCC yielding to the driver."""
    out = []
    if sig.has("assist"):
        t = sig.t("assist")
        lcc = sig.f("assist", "lcc_state")
        active = (lcc == 1) & (sig.f("assist", "lane_change_active") == 0)
        err = sig.f("assist", "lateral_offset_m") - sig.f("assist", "merge_offset_m")
        herr = sig.f("assist", "heading_error_rad") - sig.f("assist", "merge_heading_rad")
        for mask, what, unit, scale in ((active & (np.abs(err) > TH["lcc_offset_m"]), "옆 오차", "m", 1.0),
                                        (active & (np.abs(herr) > TH["lcc_heading_rad"]), "방향 오차", "°", 180 / math.pi)):
            vals = err if what == "옆 오차" else herr
            for i0, i1 in al.runs(mask, t, TH["lcc_error_s"], 0.3):
                peak = float(np.nanmax(np.abs(vals[i0:i1 + 1]))) * scale
                out.append(anomaly("lcc_error", 2 if (what == "옆 오차" and peak > 1.0) else 3, t[i0], t[i1],
                                   f"LCC {what} 큼", f"최대 {peak:.2f} {unit}, {t[i1] - t[i0]:.1f} s, 속도 {sig.at('vehicle', 'speed', t[i0], 0.5):.1f} m/s",
                                   "차로 기준선이 바뀌었거나(교차로·재시작) 추종이 늦음", "medium", score=peak))
        # Jumps of the offset while steering (the lane under the truck replaced).
        d_off = np.abs(np.diff(sig.f("assist", "lateral_offset_m")))
        same = (lcc[1:] == 1) & (lcc[:-1] == 1) & (np.diff(t) < 0.2)
        pid = sig.f("assist", "lane_path_id")
        src = sig.f("assist", "lane_source")
        changing = sig.f("assist", "lane_change_active") != 0
        for i in np.where(same & (d_off > TH["offset_jump_m"]))[0]:
            near = slice(max(0, i - 60), i + 60)
            if src[i] != src[i + 1] or changing[near].any():
                continue  # a lane change moves the reference to the side lane by design
            out.append(anomaly("offset_jump", 3, t[i], t[i + 1], "차로 오프셋이 튐",
                               f"{sig.f('assist', 'lateral_offset_m')[i]:+.2f} → {sig.f('assist', 'lateral_offset_m')[i + 1]:+.2f} m "
                               f"(path {pid[i]:.0f} → {pid[i + 1]:.0f})", "차로 파일이 바뀜(재시작·revision)", "medium",
                               score=float(d_off[i])))
        status = sig.f("assist", "lcc_status")
        for code, name in ((2, "QP 폴백"), (4, "입력 오류")):
            for i0, i1 in al.runs((lcc == 1) & (status == code), t, 0.0, 0.5):
                out.append(anomaly("mpc_fallback", 2 if code == 4 else 3, t[i0], t[i1], f"LCC MPC {name}",
                                   f"상태 {code}가 {t[i1] - t[i0]:.2f} s", "MPC가 풀지 못함", "high", score=t[i1] - t[i0]))
        sat = np.maximum(np.abs(sig.f("assist", "steering_target")), np.abs(sig.f("assist", "steering_applied")))
        for i0, i1 in al.runs((lcc == 1) & (sat >= TH["steer_sat"]), t, TH["steer_sat_s"], 0.3):
            out.append(anomaly("steer_saturation", 2, t[i0], t[i1], "조향 포화",
                               f"|조향| ≥ {TH['steer_sat']}가 {t[i1] - t[i0]:.1f} s", "회전이 트럭이 돌 수 있는 것보다 급함", "medium",
                               score=t[i1] - t[i0]))
        # LCC yields to the driver's steering (counted per episode).
        yields = al.runs(lcc == 2, t, 0.0, 0.3)
        for i0, i1 in yields:
            out.append(anomaly("lcc_yield", 3, t[i0], t[i1], "LCC가 운전자 조향에 비켜 줌",
                               f"{t[i1] - t[i0]:.1f} s, 운전자 조향 최대 {np.nanmax(np.abs(sig.many('drive', 'steering_manual', t[i0:i1 + 1], 0.3))):.2f}",
                               "운전자가 조향함", "high", score=t[i1] - t[i0], plot=False))
    if sig.has("vehicle"):
        t = sig.t("vehicle")
        v = np.nan_to_num(sig.f("vehicle", "speed"))
        lat = np.abs(v * np.nan_to_num(sig.f("vehicle", "wz")))
        k = 15
        lat = np.convolve(lat, np.ones(k) / k, mode="same")
        for i0, i1 in al.runs(lat > TH["lat_accel_mps2"], t, TH["lat_accel_s"], 0.3):
            tt = t[i0:i1 + 1]
            steering = sig.many("assist", "lcc_state", tt, 0.3, 0) == 1
            drv = np.abs(sig.many("drive", "steering_manual", tt, 0.3, 0.0)) > 0.1
            assisted = bool(np.mean(steering & ~drv) > 0.5)
            if not assisted and np.nanmax(lat[i0:i1 + 1]) < TH["driver_lat_accel_mps2"]:
                continue  # the driver's own turns: only the hard ones
            who = "어시스트(LCC 조향)" if assisted else ("운전자(어시스트 켜짐, LCC 비킴)" if _armed_mask(sig, tt).any() else "운전자")
            peak = float(np.nanmax(lat[i0:i1 + 1]))
            beyond = peak > TH["tire_lat_mps2"]
            out.append(anomaly("lateral_accel", 1 if beyond else (2 if assisted else 3), t[i0], t[i1], "횡가속 큼",
                               f"최대 {peak:.1f} m/s², {np.nanmean(v[i0:i1 + 1]) * 3.6:.0f} km/h, {who}"
                               + (f"; 타이어가 낼 수 있는 {TH['tire_lat_mps2']:.0f} m/s²를 넘음" if beyond else ""),
                               "부딪힘·긁힘 수준(곡선 속도로는 설명되지 않음)" if beyond else "곡선에서 빠름", "medium", score=peak))
    return out


NO_STEER_KINDS = ("collision", "damage", "emergency_brake", "contact", "lateral_accel", "hard_decel")


def no_steer(anomalies, episodes, t_end):
    """Leads the cause of the motion findings (NO_STEER_KINDS) that overlap an episode of the autopilot
    driving with nobody steering (audit_lib.no_steer_episodes; one still open ends at t_end) with that
    fact: when the episode started, and for a deceleration after its "braking to a stop" that the
    autopilot was stopping. Marks them with "no_steer" (the episode's start). Returns the anomalies."""
    for a in anomalies:
        if a["kind"] not in NO_STEER_KINDS:
            continue
        for e in episodes:
            end = e["end"] if e["end"] is not None else t_end
            if not (a["t1"] >= e["start"] and a["t0"] <= end):
                continue
            cap = al.lcc_capture(e["line"])
            within = (f"; 옆 {cap['offset_m']:+.2f} m·방향 {cap['heading_rad']:+.3f} rad, 잡는 범위 {cap['within_m']:.2f} m·{cap['within_rad']:.2f} rad"
                      if math.isfinite(cap["offset_m"]) and math.isfinite(cap["within_m"]) else "")
            if a["t0"] >= e["start"] - 0.5:
                lead = f"차로를 잃어 조향하지 않던 중({al.clock_text(e['start'])}부터 \"nobody steers\"{within})"
            else:
                lead = f"이 사건 중 {al.clock_text(e['start'])}에 LCC가 차로를 잃고 조향을 멈춤(\"nobody steers\"{within})"
            if a["kind"] == "hard_decel" and e["braking"] is not None and a["t0"] >= e["braking"] - 0.5:
                a["cause"] = lead + f"; 자율주행이 조향 없이 세움({al.clock_text(e['braking'])} \"braking to a stop\")"
            else:
                a["cause"] = lead + (f"; {a['cause']}" if a["cause"] else "")
            a["no_steer"] = e["start"]
            a["logs"] = [f"drive.log {al.clock_text(e['start'], 3)} {e['line'][:200]}"] + a["logs"]
            break
    return anomalies


# ---- longitudinal ---------------------------------------------------------------------------------

def longitudinal(sig):
    """Speed over the limit (with the game's tolerance), hard deceleration/acceleration beyond comfort,
    ACC speed far from its target, short time gaps and TTC to the ACC's lead, ACC emergency mode."""
    out = []
    if sig.has("vehicle") and sig.has("powertrain"):
        t = sig.t("vehicle")
        v = np.nan_to_num(sig.f("vehicle", "speed"))
        lim = sig.many("powertrain", "speed_limit", t, 1.0)
        cap = lim * (1 + TH["overspeed_tol"]) + TH["overspeed_margin_mps"]
        mask = np.isfinite(lim) & (lim > 0) & (v > cap)
        armed = _armed_mask(sig, t)
        drv_thr = sig.many("drive", "throttle_manual", t, 0.3, 0.0) > 0.05
        tl = sig.t("powertrain")
        limv = sig.f("powertrain", "speed_limit")
        changes = tl[1:][np.diff(np.nan_to_num(limv)) < -0.5] if len(tl) > 1 else np.zeros(0)
        for i0, i1 in al.runs(mask, t, TH["overspeed_s"], 1.0):
            over = float(np.nanmax((v[i0:i1 + 1] - lim[i0:i1 + 1]) * 3.6))
            share_armed = armed[i0:i1 + 1].mean()
            share_drv = drv_thr[i0:i1 + 1].mean()
            prev = changes[changes <= t[i0]]
            since = t[i0] - prev[-1] if len(prev) else math.inf
            who = "어시스트" if share_armed > 0.5 and share_drv < 0.2 else "운전자"
            cause = ("제한속도가 막 낮아짐(표지판 뒤에서 내려감)" if since < 25 else
                     "운전자가 가속" if who == "운전자" else "어시스트가 제한을 넘음")
            sev = 2 if over > TH["overspeed_safety_kmh"] and who == "어시스트" else 3
            out.append(anomaly("overspeed", sev, t[i0], t[i1], "제한속도 초과",
                               f"제한 {np.nanmedian(lim[i0:i1 + 1]) * 3.6:.0f} km/h에 최대 +{over:.1f} km/h(허용 9% + 0.5 m/s 넘음), "
                               f"{t[i1] - t[i0]:.1f} s, {who}" + (f", 제한이 {since:.0f} s 전에 낮아짐" if since < 60 else ""),
                               cause, "medium", score=over))
    t, v, a = sig.accel()
    if len(t):
        armed = _armed_mask(sig, t)
        brake_drv = sig.many("drive", "brake_manual", t, 0.3, 0.0)
        thr_drv = sig.many("drive", "throttle_manual", t, 0.3, 0.0)
        brake = sig.many("actuation", "brake_applied", t, 0.3, 0.0)
        paused = _paused_mask(sig, t)
        brake_any = brake_recent(sig, t)
        for i0, i1 in al.runs((a < -TH["comfort_decel"]) & ~paused & (brake >= TH["collision_brake"]), t, TH["comfort_decel_s"], 0.3):
            if unexplained_decel(-a[i0:i1 + 1], brake_any[i0:i1 + 1]).any():
                continue  # collisions() reports it
            who = "운전자 브레이크" if np.nanmax(brake_drv[i0:i1 + 1]) > 0.05 else ("어시스트" if armed[i0:i1 + 1].any() else "운전자")
            peak = float(-np.nanmin(a[i0:i1 + 1]))
            if who != "어시스트" and peak < TH["driver_decel"]:
                continue
            out.append(anomaly("hard_decel", 3 if who != "어시스트" or peak < 3.0 else 2, t[i0], t[i1], "급감속",
                               f"최대 {peak:.1f} m/s², {t[i1] - t[i0]:.1f} s, {np.abs(v[i0]):.1f} m/s에서, {who}",
                               "어시스트의 늦은 감속" if who == "어시스트" else "운전자가 세게 밟음", "medium", score=peak,
                               plot=who == "어시스트"))
        for i0, i1 in al.runs((a > TH["comfort_accel"]) & ~paused, t, TH["comfort_accel_s"], 0.3):
            who = "운전자 가속" if np.nanmax(thr_drv[i0:i1 + 1]) > 0.05 else ("어시스트" if armed[i0:i1 + 1].any() else "운전자")
            peak = float(np.nanmax(a[i0:i1 + 1]))
            if who != "어시스트":
                continue  # the driver's own throttle: launches in low gear reach 2.5-4.9 m/s^2 (drive 3), not the stack's
            out.append(anomaly("hard_accel", 3, t[i0], t[i1], "급가속",
                               f"최대 {peak:.1f} m/s², {t[i1] - t[i0]:.1f} s, {who}",
                               "어시스트" if who == "어시스트" else "운전자", "low", score=peak, plot=False))
    if sig.has("assist"):
        t = sig.t("assist")
        acc = sig.f("assist", "acc_active").astype(bool)
        v = sig.many("vehicle", "speed", t, 0.3)
        mode = sig.f("assist", "acc_mode")
        tgt = sig.f("assist", "target_speed_mps")
        drv = sig.f("assist", "driver_throttle").astype(bool)
        err = v - tgt
        real_lead = sig.f("assist", "lead_valid").astype(bool) & (sig.f("assist", "lead_id").astype(float) != 0)
        for sign, what in ((1, "목표보다 빠름"), (-1, "목표보다 느림")):
            # Cruise only: following a lead or stopping, the target is the set speed, not what ACC aims at.
            mask = acc & ~drv & (mode == 1) & ~real_lead & (sign * err > TH["acc_speed_err_mps"])
            for i0, i1 in al.runs(mask, t, TH["acc_speed_err_s"], 1.0):
                out.append(anomaly("acc_tracking", 3, t[i0], t[i1], f"ACC 속도가 {what}",
                                   f"차이 최대 {np.nanmax(sign * err[i0:i1 + 1]):.1f} m/s, {t[i1] - t[i0]:.1f} s, 모드 {ACC_MODES.get(int(mode[i0]), mode[i0])}",
                                   "내리막·오르막이나 가속 한계", "low", score=float(np.nanmax(sign * err[i0:i1 + 1]))))
        # Real leads only (lead_id != 0: drive_speed marks virtual leads and those past 150 m with 0).
        lead = sig.f("assist", "lead_valid").astype(bool) & (sig.f("assist", "lead_id").astype(float) != 0)
        gap = sig.f("assist", "lead_gap_m")
        lv = sig.f("assist", "lead_speed_mps")
        closing = v - lv
        with np.errstate(divide="ignore", invalid="ignore"):
            ttc = np.where(closing > 0.5, gap / closing, math.inf)
            tg = np.where(v > 5, gap / np.maximum(v, 0.1), math.inf)
        for mask, what, arr, lim in ((acc & lead & (v > 3) & (ttc < TH["ttc_s"]), "앞차와 TTC 짧음", ttc, TH["ttc_s"]),
                                     (acc & lead & (tg < TH["time_gap_s"]), "앞차와 시간 간격 짧음", tg, TH["time_gap_s"])):
            for i0, i1 in al.runs(mask, t, 0.2 if "TTC" in what else TH["gap_min_s"], 0.5):
                low = float(np.nanmin(arr[i0:i1 + 1]))
                out.append(anomaly("lead_gap", 2, t[i0], t[i1], what,
                                   f"최소 {low:.2f} s(기준 {lim} s), 간격 {np.nanmin(gap[i0:i1 + 1]):.1f} m, 속도 {np.nanmean(v[i0:i1 + 1]):.1f} m/s, "
                                   f"앞차 {np.nanmean(lv[i0:i1 + 1]):.1f} m/s", "끼어들기나 앞차 급정지, 늦은 감속", "medium", score=lim - low))
        for i0, i1 in al.runs(acc & (mode == 6), t, 0.0, 0.5):
            out.append(anomaly("acc_emergency", 2, t[i0], t[i1], "ACC 비상 모드",
                               f"{t[i1] - t[i0]:.1f} s, 간격 {np.nanmin(gap[i0:i1 + 1]):.1f} m", "앞차와 TTC 2 s 아래", "high",
                               score=t[i1] - t[i0]))
    return out


def unexplained_stops(sig):
    """Standing still with ACC on for TH unexplained_stop_s with no stop point within 15 m, no real lead
    within 25 m and the lane not ending within 15 m."""
    if not sig.has("assist"):
        return []
    t = sig.t("assist")
    acc = sig.f("assist", "acc_active").astype(bool)
    v = sig.many("vehicle", "speed", t, 0.3)
    mask = acc & (np.abs(np.nan_to_num(v, nan=1.0)) < 0.3)
    out = []
    for i0, i1 in al.runs(mask, t, TH["unexplained_stop_s"], 0.5):
        tm = t[(i0 + i1) // 2]
        lead_gap = sig.at("assist", "lead_gap_m", tm, 0.3)
        real_lead = sig.at("assist", "lead_id", tm, 0.3, 0) != 0 and sig.at("assist", "lead_valid", tm, 0.3, 0)
        remaining = sig.at("assist", "lane_remaining_m", tm, 0.3)
        stop_s = sig.at("stop", "s", tm, 0.3)
        stop_pid = sig.at("stop", "path_id", tm, 0.3)
        pid = sig.at("assist", "lane_path_id", tm, 0.3)
        stop_near = math.isfinite(stop_s) and stop_pid == pid and stop_s - front_s(sig, tm) < 15
        if stop_near or (real_lead and lead_gap < 25) or remaining < 15:
            continue
        dec = str(sig.at("behavior", "decision", tm, 0.5, ""))
        out.append(anomaly("unexplained_stop", 2, t[i0], t[i1], "이유 없이 섬(ACC 켜짐)",
                           f"{t[i1] - t[i0]:.1f} s, 앞차 {_fmt(lead_gap)} m, 차로 남음 {_fmt(remaining)} m, 판단 \"{dec[:80]}\"",
                           "판단의 정지(양보 등)이거나 ACC가 출발하지 않음", "low", score=t[i1] - t[i0]))
    return out


def lane_end_risk(sig):
    """The lane ending closer than the distance to stop at drive_speed's stopping deceleration plus 20 m,
    while armed and moving (the lane end makes a virtual stop)."""
    if not sig.has("assist"):
        return []
    t = sig.t("assist")
    v = sig.many("vehicle", "speed", t, 0.3)
    rem = sig.f("assist", "lane_remaining_m")
    need = np.nan_to_num(v) ** 2 / (2 * TH["lane_end_decel"]) + 20
    mask = (sig.f("assist", "lcc_state") > 0) & (np.nan_to_num(v) > 5) & (rem > 0) & (rem < need)
    out = []
    for i0, i1 in al.runs(mask, t, 0.5, 1.0):
        out.append(anomaly("lane_end_close", 2, t[i0], t[i1], "차로 끝이 정지 거리보다 가까움",
                           f"남은 차로 최소 {np.nanmin(rem[i0:i1 + 1]):.0f} m, 속도 {np.nanmax(v[i0:i1 + 1]) * 3.6:.0f} km/h "
                           f"(1.5 m/s²로 서려면 {np.nanmax(need[i0:i1 + 1]):.0f} m)", "차로 파일이 늦게 이어지거나 끝남", "medium",
                           score=float(np.nanmax(need[i0:i1 + 1] - rem[i0:i1 + 1]))))
    return out


# ---- stops and decisions ---------------------------------------------------------------------------

def stop_episodes(sig):
    """Runs of the planner's stop point (/ets2/planning/stop with s finite) by (reason, prefab, number,
    path)."""
    if not sig.has("stop"):
        return []
    t = sig.t("stop")
    s = sig.f("stop", "s")
    uid = sig.f("stop", "prefab_uid")
    keys = [(int(r), _uid(u), int(n), int(p)) if math.isfinite(x) else None
            for x, r, u, n, p in zip(s, sig.f("stop", "reason"), uid, sig.f("stop", "number"), sig.f("stop", "path_id"))]
    eps = al.value_runs(keys, t, gap_s=0.5)
    for e in eps:
        e["s"] = float(s[e["first"]])
    return eps


def _replay_front_s(sig, pid, t):
    """For a replay's stop (its provider's own path ids): the front bumper's s on the replay's lane file
    copies of that path (sig.lanes: path id -> [(start_s, Polyline)]), as the planner measures it (the
    pose's arc length plus truck_front_m, 6 m without it); NaN without them."""
    lanes = getattr(sig, "lanes", None)
    if not lanes or pid not in lanes:
        return math.nan
    x, y, _ = sig.pose_at(t, 0.5)
    if not math.isfinite(x):
        return math.nan
    front = sig.at("assist", "truck_front_m", t, 1.0)
    front = front if front > 0 else 6.0
    best = None
    for start_s, poly in lanes[pid]:
        s, lat, inside = poly.project(x, y)
        if inside and (best is None or abs(lat) < best[1]):
            best = (start_s + s, abs(lat))
    return best[0] + front if best and best[1] < 6.0 else math.nan


def stops(sig, eps=None):
    """Per stop episode: needed deceleration when it first appeared (front bumper to the line, margin 2 m)
    over TH stop_decel; a traffic light the game does not list (SemaphoreState); the front bumper past the
    line while the stop held (with the assistance on: it did not stop)."""
    eps = stop_episodes(sig) if eps is None else eps
    out = []
    for e in eps:
        reason, uid, number, pid = e["value"]
        t0 = e["start"]
        v = sig.at("vehicle", "speed", t0, 0.3)
        lane_pid = sig.at("assist", "lane_path_id", t0, 0.3)
        label = f"{STOP_REASONS.get(reason, reason)} {uid}:{number}" if reason in (1, 2) else \
            f"{STOP_REASONS.get(reason, reason)}" + (f" {uid}" if reason in (4, 5) else "")
        fs0 = front_s(sig, t0) if lane_pid == pid else _replay_front_s(sig, pid, t0)
        if math.isfinite(fs0) and math.isfinite(v):
            d = e["s"] - fs0
            need = al.needed_decel(v, d)
            if need > TH["stop_decel"] and v > 2.0:
                out.append(anomaly("late_stop", 2, t0, e["end"], f"정지가 늦게 뜸({label})",
                                   f"처음 뜬 때 앞범퍼에서 {d:.1f} m, {v * 3.6:.0f} km/h → 필요 감속 {_fmt(need)} m/s² (> {TH['stop_decel']})",
                                   "정지 대상을 늦게 알았거나 상태가 막 바뀜", "medium", score=min(need, 50.0)))
        if reason == 1 and sig.has("semaphores"):
            seen = False
            for tq in (t0, t0 + 0.5, t0 + 1.0):
                i = sig.ragged_index("semaphores", tq, 1.0)
                if i is None:
                    continue
                r = sig.ragged("semaphores", i, ("prefab_uid", "number"))
                if any(_uid(u) == uid and int(n) == number for u, n in zip(r["prefab_uid"], r["number"])):
                    seen = True
                    break
            if not seen:
                out.append(anomaly("light_not_in_game", 3, t0, e["end"], f"게임 목록에 없는 신호로 정지({label})",
                                   f"{e['end'] - e['start']:.1f} s 동안 정지 지점, 그때 게임 신호 목록에 그 키가 없음",
                                   "지도에는 있으나 게임이 아직 목록에 올리지 않은(먼) 신호", "medium", score=e["end"] - e["start"]))
        # Passed the line while the stop held.
        if sig.has("assist"):
            a0, a1 = sig.window("assist", e["start"], e["end"] + 0.3)
            for j in range(a0, a1):
                tj = sig.t("assist")[j]
                if sig.f("assist", "lane_path_id")[j] != pid:
                    continue
                fs = front_s(sig, tj)
                vj = sig.at("vehicle", "speed", tj, 0.3)
                if fs > e["s"] + 0.5 and vj > 0.5:
                    armed = sig.armed_at(tj) and bool(sig.at("assist", "acc_active", tj, 0.3, False))
                    out.append(anomaly("stop_passed", 2 if armed else 3, tj, e["end"], f"정지선을 넘음({label})",
                                       f"정지 지점이 있는 동안 앞범퍼가 선을 {fs - e['s']:.1f} m 넘음, {vj * 3.6:.0f} km/h, "
                                       f"{'ACC 켜짐' if armed else '운전자'}; 정지 지점은 {e['start'] - tj:+.1f} s에 뜸",
                                       "늦게 뜬 정지라 설 수 없었음" if tj - e["start"] < 3 else ("어시스트가 서지 않음" if armed else "운전자가 지나감"),
                                       "medium", score=fs - e["s"]))
                    break
    return out


def decisions(sig, flap_eps=None):
    """Flip-flopping of the planner's decisions (each part's state word, the tree's main kind, the turn
    signal command, the stop point), the decision saying standby while drive_speed is armed (or the
    reverse), planner turn signals against the truck's actual turn, lane changes withdrawn."""
    out = []
    if sig.has("behavior"):
        t = sig.t("behavior")
        dec = sig.f("behavior", "decision")
        parts = [al.decision_parts(str(x)) for x in dec]
        for key, label in (("main", "주 판단"), ("light", "신호"), ("junction", "교차로"), ("barrier", "차단기"),
                           ("stop_sign", "정지 표지판"), ("destination", "목적지"), ("junction_blinker", "교차로 깜빡이")):
            if key == "main":
                vals = [al.main_kind(p["main"]) if al.main_kind(p["main"]) not in ("keep", "standby") else "" for p in parts]
            elif key == "junction_blinker":
                vals = [p[key] for p in parts]
            elif sig.has("stop"):
                continue  # the stop topic's keyed runs below tell one light from the next; the words do not
            else:
                # Only the states that act on the truck: "go" coming and going between junctions is normal.
                vals = [w if w in ("stop", "yield", "stopping") else "" for w in (al.state_word(p[key]) for p in parts)]
            runs_ = al.value_runs(vals, t)
            flagged = set()
            for e, why in al.flapping(runs_, TH["flap_short_s"], TH["flap_again_s"]):
                flagged.add(e["first"])
                full = str(dec[e["first"]])
                out.append(anomaly("decision_flap", 3, e["start"], e["end"], f"판단이 깜빡임({label}: {e['value']})",
                                   f"{why}; \"{full[:110]}\"", "판단 입력이 경계에서 오락가락", "medium", score=1.0, plot=False))
            for e in runs_:
                if e["first"] not in flagged and e["last"] == e["first"] and e["first"] > 0:
                    out.append(anomaly("decision_flap", 3, e["start"], e["end"], f"판단이 한 틱만 바뀜({label}: {e['value']})",
                                       f"한 틱(0.1 s)만; \"{str(dec[e['first']])[:110]}\"", "판단 입력이 한 틱 동안 튐", "medium",
                                       score=0.5, plot=False))
        # Stops for a traffic light whose state the planner does not know (not in the game's list).
        unknown = ["stop (state unknown)" if al.state_word(p["light"]) == "stop" and "state unknown" in p["light"] else "" for p in parts]
        for e in al.value_runs(unknown, t, gap_s=1.0):
            shown = "light" in parts[e["first"]]["shown_only"]
            words = sorted({parts[k]["light"] for k in range(e["first"], e["last"] + 1)})
            out.append(anomaly("light_state_unknown", 3, e["start"], e["end"], "상태를 모르는 신호로 정지 판단" + (" [표시만]" if shown else ""),
                               f"{e['end'] - e['start']:.1f} s; " + ", ".join(f"\"{w}\"" for w in words),
                               "지도의 신호가 게임 목록에 아직 없음(먼 신호거나 게임에 없는 신호)", "medium", score=e["end"] - e["start"],
                               plot=False))
        # Decision vs drive_speed's arming, where the relay's DriveState is known (a sample within 0.5 s): the
        # recorder subscribes to the topics one by one, and the fifth drive's DriveState came 2.1 s after the
        # planner's first decision (23:41:00.3 / 02.4) while drive_speed was armed (drive.log 23:40:59.9).
        armed = _armed_mask(sig, t)
        known = np.isfinite(sig.many("drive", "armed", t, 0.5, math.nan))
        standby = np.array([p["main"].startswith("standby") for p in parts])
        for mask, what in ((known & armed & standby, "판단은 standby인데 어시스트가 켜져 있음"),
                           (known & ~armed & ~standby & (dec != ""), "어시스트가 꺼졌는데 판단은 주행 중")):
            for i0, i1 in al.runs(mask, t, 1.0, 0.3):
                out.append(anomaly("decision_state", 3, t[i0], t[i1], what, f"{t[i1] - t[i0]:.1f} s; \"{str(dec[i0])[:90]}\"",
                                   "planner가 어시스트 상태를 늦게 받음", "medium", score=t[i1] - t[i0], plot=False))
        # Lane change aborts in the state machine.
        fsm = sig.f("behavior", "fsm_state")
        note = sig.f("behavior", "fsm_note")
        for e in al.value_runs([s if s == "Abort" else "" for s in fsm], t):
            out.append(anomaly("lane_change_abort", 3, e["start"], e["end"], "차선 변경 중단(상태기계 Abort)",
                               f"\"{note[e['first']]}\"; 판단 \"{str(dec[max(0, e['first'] - 1)])[:90]}\"",
                               str(note[e["first"]]) or "이유 없어짐", "high", score=1.0, plot=False))
    if sig.has("turn_signal"):
        t = sig.t("turn_signal")
        cmd = sig.f("turn_signal", "data")
        eps = al.value_runs([int(c) for c in cmd], t)
        for e, why in _short_or_again(eps):
            out.append(anomaly("decision_flap", 3, e["start"], e["end"], f"깜빡이 명령이 깜빡임({e['value']:+d})", why,
                               "판단 입력이 경계에서 오락가락", "medium", score=1.0, plot=False))
        out.extend(_blinker_vs_turn(sig, eps))
    if sig.has("stop"):
        eps = stop_episodes(sig) if flap_eps is None else flap_eps
        for e, why in _short_or_again(eps):
            r, uid, n, _ = e["value"]
            out.append(anomaly("decision_flap", 3, e["start"], e["end"], f"정지 지점이 깜빡임({STOP_REASONS.get(r, r)} {uid}:{n})",
                               why, "판단 입력이 경계에서 오락가락", "medium", score=1.0, plot=False))
    return out


def lane_changes(sig):
    """Per turn signal lane change drive_speed ran (AssistState.lane_change_active): started less than
    early_s after the planner asked for that side (the assistance's own signal waits 3 s,
    control/lane_change_request.hpp) while the driver's lever was not on before; the truck back near
    its old lane 10 s after (the target lane merged or ended); and the planner's state machine in
    Done longer than done_s (it waits there while the reason stands)."""
    out = []
    early_s, done_s = 2.5, 10.0
    if sig.has("assist"):
        t = sig.t("assist")
        act = sig.f("assist", "lane_change_active")
        starts = [i for i in range(1, len(act)) if act[i] != 0 and act[i - 1] == 0]
        cmd_t = sig.t("turn_signal") if sig.has("turn_signal") else np.zeros(0)
        cmd = sig.f("turn_signal", "data") if sig.has("turn_signal") else np.zeros(0)
        for i in starts:
            ts, side = float(t[i]), int(act[i])
            # The planner's lane change command (+-1) on that side before the start.
            k = np.where((cmd_t <= ts) & (cmd_t >= ts - 10) & (cmd == side))[0]
            if len(k):
                runs_ = al.runs(np.isin(np.arange(len(cmd)), k), cmd_t, 0.0, 0.3)
                c0 = float(cmd_t[runs_[-1][0]]) if runs_ else float(cmd_t[k[0]])
                lever = "blinker_left" if side < 0 else "blinker_right"
                before = sig.many("powertrain", lever, np.arange(c0 - 2.0, c0 - 0.2, 0.1), 0.3, 0.0) > 0.5
                if ts - c0 < early_s and not before.any():
                    out.append(anomaly("lane_change_early", 3, c0, ts, "어시스트 깜빡이 뒤 너무 일찍 시작한 차선 변경",
                                       f"planner가 {'왼쪽' if side < 0 else '오른쪽'}을 낸 지 {ts - c0:.2f} s 만에 옮기기 시작(어시스트 깜빡이는 3 s 켠 뒤가 규칙), "
                                       "운전자 레버는 그 전에 꺼져 있었음", "어시스트가 켠 깜빡이를 운전자 것으로 본 판정 순서", "medium",
                                       score=early_s - (ts - c0)))
            # Where the truck is 10 s after against the lane it left.
            j = sig.ragged_index("lane", ts, 2.0)
            if j is None:
                continue
            r = sig.ragged("lane", j, ("x", "y"))
            old = al.Polyline(np.stack([r["x"], r["y"]], axis=1))
            x0, y0, _ = sig.pose_at(ts)
            x1, y1, _ = sig.pose_at(ts + 10.0, 0.5)
            if not (math.isfinite(x0) and math.isfinite(x1)):
                continue
            _, lat0, in0 = old.project(x0, y0)
            _, lat1, in1 = old.project(x1, y1)
            moved = lat1 - lat0
            if in1 and abs(moved) < 1.5 and sig.at("vehicle", "speed", ts + 10.0, 0.5) > 3:
                out.append(anomaly("lane_change_back", 3, ts, ts + 10.0, "차선 변경 뒤 원래 차로로 돌아옴",
                                   f"{'왼쪽' if side < 0 else '오른쪽'} 변경 시작 10 s 뒤 원래 차로에서 옆 {moved:+.1f} m(차로 하나는 3–4.5 m)",
                                   "옮긴 차로가 합류해 끝났거나 변경이 끊김", "medium", score=1.5 - abs(moved)))
    if sig.has("behavior"):
        t = sig.t("behavior")
        fsm = sig.f("behavior", "fsm_state")
        dec = sig.f("behavior", "decision")
        for e in al.value_runs([s if s == "Done" else "" for s in fsm], t):
            if e["end"] - e["start"] > done_s:
                out.append(anomaly("lane_change_stuck", 3, e["start"], e["end"], "차선 변경 상태기계가 Done에 오래 머묾",
                                   f"{e['end'] - e['start']:.0f} s; \"{str(dec[e['first']])[:100]}\"",
                                   "이유(경로 차로 등)가 남아 Done에서 나오지 못함", "medium", score=e["end"] - e["start"], plot=False))
    return out


def _short_or_again(eps, short_s=1.0):
    """Commands that act on the truck (turn signal, stop point): a run shorter than short_s on its own
    (a blip: the truck brakes or blinks for nothing), or flapping()."""
    out = {id(e): (e, why) for e, why in al.flapping(eps, TH["flap_short_s"], TH["flap_again_s"])}
    for e in eps:
        if id(e) not in out and e["end"] - e["start"] < short_s:
            out[id(e)] = (e, f"{e['end'] - e['start']:.1f} s만 켜짐")
    return sorted(out.values(), key=lambda p: p[0]["start"])


def _blinker_vs_turn(sig, eps):
    """A junction turn signal (+-2) against the truck's heading change from its start to 80 m past its end."""
    out = []
    if not sig.has("pose"):
        return out
    pt = sig.t("pose")
    x, y, yaw = sig.f("pose", "x"), sig.f("pose", "y"), sig.f("pose", "yaw")
    dist = al.path_length(x, y)
    for e in eps:
        if abs(e["value"]) != 2:
            continue
        side = -1 if e["value"] < 0 else 1
        i0 = int(np.searchsorted(pt, e["start"]))
        i1 = int(np.searchsorted(pt, e["end"]))
        if i0 >= len(pt) or i1 >= len(pt):
            continue
        if np.any(sig.many("vehicle", "speed", np.arange(e["start"], e["end"] + 5.0, 0.2), 0.5, 0.0) < -0.3):
            continue  # reversing within it: the heading change says nothing about the turn
        steering = sig.many("assist", "lcc_state", np.arange(e["start"], e["end"] + 3.0, 0.2), 0.5, 0.0) == 1
        if steering.mean() < 0.7:
            continue  # the driver drove: the truck's way says nothing about the planner's lane
        # The junction blinker runs from before the junction to the end of its turn: its own span and 20 m.
        length = dist[i1] - dist[i0] + 20
        dh = al.heading_change(x, y, yaw, dist, dist[i0], length)
        ok = al.turn_side_ok(side, dh, 15.0)
        if ok is False:
            out.append(anomaly("blinker_mismatch", 3, e["start"], e["end"],
                               f"교차로 깜빡이({'왼쪽' if side < 0 else '오른쪽'})와 반대로 돎",
                               f"깜빡이 {e['end'] - e['start']:.1f} s, 트럭의 방향 변화 {dh:+.0f}°(왼쪽 +)",
                               "차로가 경로와 다른 쪽으로 감, 또는 깜빡이 방향 오류", "medium", score=abs(dh)))
        elif ok is None and math.isfinite(dh) and e["end"] - e["start"] > 2.0 and abs(dh) < 8:
            out.append(anomaly("blinker_mismatch", 3, e["start"], e["end"],
                               f"교차로 깜빡이({'왼쪽' if side < 0 else '오른쪽'})를 켰는데 거의 직진",
                               f"깜빡이 {e['end'] - e['start']:.1f} s, 트럭의 방향 변화 {dh:+.0f}°",
                               "갈림길·출구의 깜빡이(방향 변화가 작음)이거나 차로가 회전하지 않음", "low", score=1.0, plot=False))
    return out


def policy(sig, logs):
    """The learned policy's failures (PolicyStatus ok false, planner.log "Policy unavailable")."""
    out = []
    if sig.has("policy"):
        t = sig.t("policy")
        bad = ~sig.f("policy", "ok").astype(bool)
        errs = sig.f("policy", "error")
        if bad.any():
            words = sorted({str(e) for e in errs[bad] if str(e)})
            spans = al.runs(bad, t, 0.0, 2.0)
            obs = sig.f("policy", "bad_obs", "") if "policy/bad_obs" in sig.d else np.full(len(t), "")
            idx = sorted({i for s in obs[bad] for i in str(s).split(",") if i})
            # Was the game paused (VehicleState speed NaN) at or just before each failure?
            paused_near = [bool(np.any(sig.many("vehicle", "paused", np.arange(t[a] - 2.0, t[b] + 0.1, 0.1), 0.5, 0.0) > 0.5))
                           for a, b in spans]
            cause = "모델 출력이 숫자가 아님(NaN)"
            if idx:
                cause += f": 관측 {', '.join(idx)}번이 NaN(JSON null)"
                if "0" in idx:
                    cause += "; 0번은 자차 속도(policy_io.hpp Obs::speed)"
            if any(paused_near):
                cause += f"; 실패 구간 {sum(paused_near)}/{len(spans)}개가 게임 일시정지(VehicleState 속도 NaN)와 겹침"
            out.append(anomaly("policy_error", 4, t[bad][0], t[bad][-1], "학습 정책 실패(섀도 모드)",
                               f"{int(bad.sum())}/{len(t)} 메시지 ok=false ({', '.join(words) or '이유 없음'}), 구간 {len(spans)}개: "
                               + ", ".join(f"{al.clock_text(t[a])}–{al.clock_text(t[b])}" for a, b in spans[:6]),
                               cause, "high" if idx else "medium", score=float(bad.sum()), plot=False))
    elif logs.planner["policy_errors"]:
        pe = logs.planner["policy_errors"]
        out.append(anomaly("policy_error", 4, pe[0][0], pe[-1][0], "학습 정책 실패(로그)",
                           f"{len(pe)}번: " + "; ".join(b for _, b in pe[:3]), "모델 출력 오류", "high", score=len(pe), plot=False))
    return out


# ---- route and lane (provider) ---------------------------------------------------------------------

def _route_at(logs, t):
    """The latest route read at t: (revision, prefabs, unavailable) or None."""
    r = [x for x in logs.follow["routes"] if x["t"] <= t]
    return r[-1] if r else None


def _passes(sig, x, y, t_from, near_m=25.0):
    """Times the truck came within near_m of (x, y) after t_from (one per approach)."""
    if not sig.has("pose"):
        return []
    pt = sig.t("pose")
    i0 = int(np.searchsorted(pt, t_from))
    d = np.hypot(sig.f("pose", "x")[i0:] - x, sig.f("pose", "y")[i0:] - y)
    near = d < near_m
    out = []
    for a, b in al.runs(near, pt[i0:], 0.0, 5.0):
        out.append(float(pt[i0 + a + int(np.argmin(d[a:b + 1]))]))
    return out


# The ends where the lane stops at the route's end or an entry (the provider's P1-7 and P1-14 end reasons):
# no dead end chosen instead of the route.
SITE_END_REASONS = ("route_end", "site_entry", "ferry")


def site_end_verdict(reason, site=None, route=False, goal_m=math.nan, dest_stops=(), route_gone=None, main=True):
    """What a lane end at the route's end or an entry is (P1-16): (severity, title, cause, confidence).
    reason: route_end, site_entry or ferry; site: audit_lib's site line at the end (kind, name) or None;
    route: a game route was loaded when the provider wrote the end; goal_m: the lane's end to the route's goal
    (the provider's "the route ends" line); dest_stops: the planner's destination stop runs (start, end) near
    it; route_gone: (t, distance of the truck from the end) when the game's route disappeared after the truck
    came near, or None. route_end is the destination (the provider writes it where the route ends, at a
    facility's entry too); ferry, a terminal the route takes or the walker's default rule reached; site_entry
    with a route, a facility the route does not end at: the walk left the route or the route crosses a facility
    without a truck curve (2); without a route the default rule's end there, as a dead end."""
    where = al.site_text(site)
    lane = "따르는" if main else "옆"
    names = {"route_end": "경로 끝(route_end)", "site_entry": "시설 입구(site_entry)", "ferry": "페리·열차 입구(ferry)"}
    title = f"{lane} 차로 파일이 {names.get(reason, reason)}에서 끝남" + (f": {where}" if where else "")
    facts = []
    if math.isfinite(goal_m):
        facts.append(f"차로 끝이 경로 goal에서 {goal_m:.1f} m")
    dest_stops = sorted(dest_stops)
    if dest_stops:
        # From the first run to the last (a nearer stop, e.g. a junction's yield, breaks it into runs).
        facts.append(f"planner 목적지 정지 {al.clock_text(dest_stops[0][0])}–{al.clock_text(dest_stops[-1][1])}"
                     + (f"(그 사이 {len(dest_stops) - 1}번 다른 정지가 앞섬)" if len(dest_stops) > 1 else ""))
    if route_gone:
        facts.append(f"게임 경로가 {al.clock_text(route_gone[0])}에 사라짐" +
                     (f"(트럭이 그 끝 {route_gone[1]:.0f} m 앞)" if math.isfinite(route_gone[1]) else ""))
    tail = ("; " + "; ".join(facts)) if facts else ""
    if reason == "route_end":
        return 5, title, "목적지: 게임 경로의 끝" + (f"({where} 입구)" if where else "") + tail, "high"
    if reason == "ferry":
        why = "경로가 페리(열차)로 이어짐: 자율주행은 터미널 입구에서 섬" if route else "경로 없이 기본 규칙 차로가 페리 터미널로 감"
        return 5, title, why + tail, "high"
    if route:
        return (2 if main else 3), title, ("경로가 있는데 경로 끝이 아닌 시설 입구에서 끝남: 차로가 경로를 벗어났거나 경로가 트럭 곡선 없는 "
                                           "시설을 지남") + tail, "medium"
    return 5, title, "경로 없이 기본 규칙 차로가 시설로 들어가는 길에서 끝남(막다른 길과 같음)" + tail, "high"


def provider(sig, logs):
    """From follow.log (and the recording): lane ends (road_end, loop, player_blocked, ...) where the truck
    got to them (the route's end and entries: site_end_verdict), prefabs crossed without curves,
    route_lane_mismatch events, exits chosen off the route while a route is loaded, the game route
    recalculated (revision jumps), the provider losing the lane while the assistance is armed, lane restarts
    (path id changes) and their speed."""
    out = []
    f = logs.follow
    # Which walk each prefab line came from: the followed lane's (main) or the lanes beside it.
    truck_xy = (lambda t: sig.pose_at(t, 2.0)[:2]) if sig.has("pose") else None
    prefabs = al.assign_walks(f["prefabs"], f["status"], truck_xy)
    # Lane ends other than the distance limit: once per node (the followed lane's first).
    seen = {}
    for e in f["ends"]:
        e["path_id"] = al.end_path(e["t"], e["reason"], f["status"])
        e["main"] = e["path_id"] is not None
        key = (e["reason"], e["node"])
        if key not in seen or (e["main"] and not seen[key]["main"]):
            seen[key] = e
    dest_eps = [e for e in stop_episodes(sig) if e["value"] and e["value"][0] == 3]
    for (reason, node), e in seen.items():
        passes = _passes(sig, e["x"], e["y"], e["t"], 30.0)
        t_at = passes[0] if passes else e["t"]
        if reason in SITE_END_REASONS:
            # The route's end or an entry: what it is, with its evidence (the site, the goal, the planner's
            # destination stop, the game's route disappearing after the truck came near).
            site = al.site_at(f.get("sites", []), e["t"])
            r = _route_at(logs, e["t"])
            route = bool(r and not r["unavailable"] and r["prefabs"] > 0)
            ends = [x for x in f.get("route_ends", []) if abs(x["t"] - e["t"]) <= 0.05]
            goal_m = ends[-1]["goal_m"] if ends else math.nan
            # The planner's destination stops on the same provider path (its stop point's path_id) around then.
            stops = [(d["start"], d["end"]) for d in dest_eps if d["end"] >= e["t"] - 5 and d["start"] <= t_at + 60
                     and (e["path_id"] is None or d["value"][3] == int(e["path_id"]))]
            gone = None
            for rr in f["routes"]:
                if rr["t"] > e["t"] and rr["unavailable"] and rr["t"] <= t_at + 120:
                    x, y, _ = sig.pose_at(rr["t"], 2.0) if sig.has("pose") else (math.nan, math.nan, math.nan)
                    gone = (rr["t"], math.hypot(x - e["x"], y - e["y"]) if math.isfinite(x) else math.nan)
                    break
            sev, title, cause, conf = site_end_verdict(reason, site, route, goal_m, stops, gone, e["main"])
            logs_ = [e["line"]] + ([site["line"]] if site else []) + ([ends[-1]["line"]] if ends else [])
            out.append(anomaly("lane_end_site" if e["main"] else "lane_end_side", sev if passes or sev != 2 else 3, e["t"], t_at, title,
                               f"node {node} (prefab {e['after']} 뒤), ({e['x']:.0f}, {e['y']:.0f})" +
                               (f"; 트럭이 {al.clock_text(t_at)}에 그 끝 30 m 안에 옴" if passes else "; 트럭은 그 끝에 가지 않음"),
                               cause, conf, logs=logs_, score=(2.0 if passes else 0.5) + (1.0 if e["main"] else 0.0), x=e["x"], y=e["y"],
                               plot=e["main"] and sev <= 2))
            out[-1]["path_id"] = e["path_id"]
            out[-1]["end_reason"] = reason
            continue
        label = {"road_end": "길 끝(road_end)", "loop": "순환(loop)", "player_blocked": "플레이어에게 막힌 길"}.get(reason, reason)
        out.append(anomaly("lane_end" if e["main"] else "lane_end_side", 2 if (passes and e["main"]) else 3, e["t"], t_at,
                           f"{'따르는' if e['main'] else '옆'} 차로 파일이 {label}에서 끝남",
                           f"node {node} (prefab {e['after']} 뒤), ({e['x']:.0f}, {e['y']:.0f})" +
                           (f"; 트럭이 {al.clock_text(t_at)}에 그 끝 30 m 안에 옴" if passes else "; 트럭은 그 끝에 가지 않음"),
                           "경로가 있는 길이면 provider가 경로 대신 막다른 길을 고름" if reason != "loop" else "경로가 끝났거나 회전교차로에서 출구를 못 고름",
                           "medium", logs=[e["line"]], score=(2.0 if passes else 0.5) + (1.0 if e["main"] else 0.0), x=e["x"], y=e["y"],
                           plot=e["main"]))
        out[-1]["path_id"] = e["path_id"]
    for e in f["no_curves"]:
        main = al.line_is_main(e["t"], prefabs, f["status"])
        out.append(anomaly("no_curves", 2 if main else 3, e["t"], e["t"],
                           f"곡선 없는 prefab을 지나는 {'따르는' if main else '옆'} 차로({e['model']} {e['uid']})",
                           f"{e['length_m']:.1f} m를 옆 {e['lateral_m']:.2f} m로 곧게 지남(회전 {e['turn_deg']:.0f}°)",
                           "prefab에 내비 곡선이 없어 직선으로 이음", "high", logs=[e["line"]], score=1.0, plot=main))
    # Route events of the status lines (route_lane_mismatch): once per prefab.
    mism = {}
    for t, st in f["status"]:
        for ev in st.get("route_events") or []:
            if ev.get("type") == "route_lane_mismatch":
                mism.setdefault(ev.get("prefab"), (t, ev, st.get("path_id"), st.get("route_revision")))
    prefab_xy = {p["uid"]: (p["x"], p["y"]) for p in f["prefabs"]}
    for uid, (t, ev, pid, rev) in mism.items():
        xy = prefab_xy.get(uid)
        passes = _passes(sig, *xy, t, 30.0) if xy else []
        t_at = passes[0] if passes else t
        # The game's route changed before the truck got there: the event was the old route's.
        now = _route_at(logs, t_at)
        stale = rev is not None and now is not None and not now["unavailable"] and now["revision"] != rev
        out.append(anomaly("route_mismatch", 3 if stale else 2, t, t_at, f"차로가 경로 출구에 갈 수 없음(prefab {uid})",
                           f"route_lane_mismatch: path {pid}의 s={ev.get('s', math.nan):.0f}, 경로 출구 node {ev.get('exit_node')}, "
                           f"갈 수 있는 차로 {ev.get('lanes_ok')} (지금 {ev.get('lane')})" + (f"; 트럭이 {al.clock_text(t_at)}에 지남" if passes else "")
                           + (f"; 경로 revision {rev}의 판단, 트럭이 지날 때는 revision {now['revision']}" if stale else ""),
                           "옛 경로 revision의 판단(그 뒤 게임이 경로를 바꿈)" if stale else "따라가는 차로가 경로의 회전 차로가 아님",
                           "medium" if stale else "high", score=2.0, x=xy[0] if xy else math.nan, y=xy[1] if xy else math.nan))
        out[-1]["stale"] = stale
    # Exits chosen off the route while a route is loaded. The walk logs its prefabs in order; the first
    # multi-exit prefab not taken by the route rule after one that was is where the lane leaves the
    # route (severity 2); the next ones are on a lane already off it (3). Once per prefab and exit.
    done = set()
    on_route = True
    resets = sorted(t for t, st in f["status"] if st.get("reset"))
    route_reads = sorted(r["t"] for r in f["routes"])
    marks = sorted(resets + route_reads)
    k_mark = 0
    pt = sig.t("pose") if sig.has("pose") else np.zeros(0)
    px, py, pyaw = (sig.f("pose", n) for n in ("x", "y", "yaw")) if sig.has("pose") else (None, None, None)
    pdist = al.path_length(px, py) if sig.has("pose") else None
    route_exit = {}  # (prefab uid, entry rank) -> (exit, t, line) of its last route-rule choice
    for p in prefabs:
        while k_mark < len(marks) and marks[k_mark] <= p["t"] + 0.2:
            on_route = True
            k_mark += 1
        if not p.get("main"):
            continue  # the lanes beside the followed one and probe walks
        route = _route_at(logs, p["t"])
        if not route or route["unavailable"] or route["prefabs"] == 0:
            continue
        if p["rule"].startswith("route"):
            on_route = True
            route_exit[(p["uid"], p["rank_in"])] = (p["exit"], p["t"], p["line"], route["revision"])
            continue
        before = route_exit.get((p["uid"], p["rank_in"]))
        # Only within one revision: a new route may leave the prefab by another exit or not pass it at all.
        if before and before[0] != p["exit"] and before[3] == route["revision"]:
            # The same prefab walked again (a restart inside it, a new revision) leaves by another exit than
            # the route's it took before: the lane left the route here.
            on_route = False
            if (p["uid"], p["exit"]) in done:
                continue
            done.add((p["uid"], p["exit"]))
            wide = [(t, b) for t, b in logs.drive["events"] if p["t"] - 15 <= t <= p["t"] and "wide turn" in b]
            moved = [(t, b) for t, b in logs.drive["events"] if p["t"] - 10 <= t <= p["t"] and b.startswith("Lane change to the")
                     and " over " in b]
            asked = [(t, d) for t, d in logs.planner["decisions"] if moved and moved[-1][0] - 20 <= t <= moved[-1][0]
                     and re.match(r"^lane change (left|right) \(route\)", d)]
            mover = (f"planner의 경로 차선 변경(\"{asked[0][1].split(':')[0]}\" {al.clock_text(asked[0][0])})" if asked else "차선 변경")
            passes = _passes(sig, p["x"], p["y"], p["t"], 25.0)
            t_at = passes[0] if passes else p["t"]
            chosen = next((e for e in p["exits"] if e[0] == p["exit"]), None)
            out.append(anomaly("route_flip", 2, p["t"], t_at, f"같은 prefab에서 경로 출구가 다른 출구로 바뀜(prefab {p['uid']})",
                               f"{al.clock_text(before[1])}에는 route {before[0]}, {al.clock_text(p['t'])}에는 {p['rule']} {p['exit']}"
                               f"({_fmt(chosen[3] if chosen else math.nan, 0)}°, 이번에 나열된 출구 {len(p['exits'])}개)"
                               + (f"; 그 {p['t'] - wide[-1][0]:.1f} s 전 drive_speed: \"{wide[-1][1][:90]}\"" if wide else "")
                               + (f"; 트럭이 {al.clock_text(t_at)}에 지남" if passes else "")
                               + (f"; 그 {p['t'] - moved[-1][0]:.1f} s 전 차선 변경: \"{moved[-1][1][:90]}\"" if moved else ""),
                               (f"{mover}으로 들어간 차로가 경로 출구에 닿지 않음: 차선 변경이 들어간 차로의 결과"
                                "(provider는 트럭이 있는 그 차로에서 다시 시작함)" if moved else
                                "provider가 차로를 그 prefab 안에서 다시 시작하며 경로 출구에 닿지 않는 곡선에서 출발"
                                + ("(크게 돌기로 옮긴 위치에서 다른 곡선이 가까워짐)" if wide else "")), "high",
                               logs=[before[2], p["line"]] + [f"drive.log {al.clock_text(t, 3)} {b[:150]}" for t, b in (moved or wide)[-1:]],
                               score=4.0, x=p["x"], y=p["y"]))
            continue
        if len({e[0] for e in p["exits"]}) < 2:
            continue
        leaves = on_route
        on_route = False
        if (p["uid"], p["exit"]) in done:
            continue
        done.add((p["uid"], p["exit"]))
        chosen = next((e for e in p["exits"] if e[0] == p["exit"]), None)
        passes = _passes(sig, p["x"], p["y"], p["t"], 25.0)
        t_at = passes[0] if passes else p["t"]
        dh = math.nan
        if passes and len(pt):
            i = int(np.searchsorted(pt, t_at))
            dh = al.heading_change(px, py, pyaw, pdist, pdist[min(i, len(pt) - 1)] - 30, 60)
        exits = ", ".join(f"{e[0]}({e[3]:.0f}°)" for e in p["exits"])
        other_way = passes and math.isfinite(dh) and chosen is not None and abs(abs(dh) - chosen[3]) > 30
        title = (f"차로가 경로를 벗어나는 곳(prefab {p['uid']})" if leaves else f"경로를 벗어난 차로의 출구 선택(prefab {p['uid']})")
        out.append(anomaly("route_off", 2 if leaves else 3, p["t"], t_at, title,
                           f"규칙 {p['rule']} {p['exit']}({chosen[3]:.0f}°) / 출구 {exits}; 경로 revision {route['revision']}({route['prefabs']} prefab)"
                           + (f"; 트럭이 {al.clock_text(t_at)}에 지나며 방향 {_fmt(dh, 0)}°" + (" — 차로가 고른 출구와 다른 쪽으로 감" if other_way else "")
                              if passes else "; 트럭은 지나지 않음"),
                           "앞 prefab까지는 경로 출구를 따랐는데 여기서 경로 규칙이 쓰이지 않음(경로 출구가 이 차로에서 닿지 않거나 "
                           "경로 항목과 맞추지 못함)" if leaves else "이미 경로 밖에 있는 차로", "high" if (leaves and other_way) else "medium",
                           logs=[p["line"]], score=(2.0 if leaves else 1.0) + (1.0 if other_way else 0.0) + (0.5 if passes else 0.0),
                           x=p["x"], y=p["y"], plot=leaves))
    # Game route recalculations: revision going up between reads (down: a new game session's numbering).
    routes = f["routes"]
    pauses = []
    if sig.has("vehicle"):
        vt = sig.t("vehicle")
        pauses = [(vt[a], vt[b]) for a, b in al.runs(sig.f("vehicle", "paused"), vt, 0.0, 1.0)]
    jumps = []
    if len(pt) > 1:
        step = np.hypot(np.diff(px), np.diff(py))
        jumps = list(pt[1:][step > 50])
    for a, b in zip(routes, routes[1:]):
        if b["revision"] > a["revision"] and not b["unavailable"]:
            jump = b["revision"] - a["revision"]
            moved = any(a["t"] <= p0 <= b["t"] or a["t"] <= p1 <= b["t"] for p0, p1 in pauses) or any(a["t"] <= j <= b["t"] for j in jumps)
            reversing = sig.has("vehicle") and bool(np.any(sig.many("vehicle", "speed", np.arange(a["t"], b["t"], 0.5), 0.5, 0.0) < -0.5))
            out.append(anomaly("route_recalc", 3 if moved else (2 if jump > 1 else 3), b["t"], b["t"],
                               f"게임이 경로를 다시 계산(revision {a['revision']} → {b['revision']})",
                               f"prefab {a['prefabs']} → {b['prefabs']}; 앞 읽기 {al.clock_text(a['t'])}"
                               + (f"; 그 사이 {jump - 1}번 더 바뀜(읽지 않음)" if jump > 1 else "")
                               + ("; 그 사이 일시정지·위치 이동이 있었음" if moved else "") + ("; 그 사이 트럭이 후진함" if reversing else ""),
                               "일시정지·위치 이동 뒤 다시 계산" if moved else "트럭이 경로를 벗어나 게임이 경로를 새로 냄(또는 목적지 변경)",
                               "medium", logs=[b["line"]], score=float(jump)))
            out[-1]["moved"] = moved
            out[-1]["revision"] = b["revision"]
    # Provider has no lane while armed.
    errs = [(t, st) for t, st in f["status"] if st.get("error")]
    err_times = np.array([t for t, _ in errs])
    if len(err_times):
        armed = _armed_mask(sig, err_times)
        for i0, i1 in al.runs(armed, err_times, 0.0, 2.0):
            st = errs[i0][1]
            out.append(anomaly("lane_lost", 2, err_times[i0], err_times[i1], "어시스트가 켜진 채 provider 차로 없음",
                               str(st.get("error"))[:120], "트럭이 지도 차로에서 벗어남", "high", score=err_times[i1] - err_times[i0]))
    # Lane restarts while armed (path id changes).
    if sig.has("assist"):
        t = sig.t("assist")
        pid = sig.f("assist", "lane_path_id")
        lcc = sig.f("assist", "lcc_state")
        for i in np.where((np.diff(pid) != 0) & (pid[1:] != 0) & (pid[:-1] != 0))[0]:
            v = sig.at("vehicle", "speed", t[i + 1], 0.3)
            off = sig.f("assist", "lateral_offset_m")[i + 1]
            ch = sig.f("assist", "lane_change_active")[max(0, i - 50):i + 2]
            if np.any(ch != 0):
                continue  # a lane change moves to the side lane's file by design
            out.append(anomaly("lane_restart", 2 if abs(off) > 1.0 else 3, t[i + 1], t[i + 1],
                               f"차로 재시작(path {pid[i]:.0f} → {pid[i + 1]:.0f})",
                               f"{_fmt(v * 3.6 if math.isfinite(v) else v, 0)} km/h, 새 차로에서 옆 {off:+.2f} m, LCC {int(lcc[i + 1])}",
                               "provider가 차로를 새로 시작(차로 끝·트럭이 차로를 벗어남·revision)", "medium", score=abs(off),
                               plot=abs(off) > 1.0))
    return out


def loops(sig):
    """Passing the same place again the same way (circling): revisits() grouped into episodes."""
    if not sig.has("pose"):
        return []
    pt = sig.t("pose")
    step = max(1, int(round(1.0 / max(np.median(np.diff(pt)), 1e-3)))) if len(pt) > 2 else 1
    idx = np.arange(0, len(pt), step)
    t, x, y, yaw = pt[idx], sig.f("pose", "x")[idx], sig.f("pose", "y")[idx], sig.f("pose", "yaw")[idx]
    v = sig.many("vehicle", "speed", t, 0.5)
    moving = np.abs(np.nan_to_num(v)) > 1.0
    hits = [(i, j) for i, j in al.revisits(t, x, y, yaw) if moving[i]]
    if not hits:
        return []
    out = []
    mask = np.zeros(len(t), dtype=bool)
    first = {}
    for i, j in hits:
        mask[i] = True
        first[i] = j
    dist = al.path_length(x, y)
    for a, b in al.runs(mask, t, 3.0, 20.0):
        js = [first[i] for i in range(a, b + 1) if i in first]
        lap = float(dist[a] - dist[min(js)]) if js else math.nan
        # Every pass over the place where the revisit started, the same way.
        near = (np.hypot(x - x[a], y - y[a]) < 10) & (np.abs(al.angle_diff(yaw, yaw[a])) < math.radians(45))
        passes = [float(t[p0]) for p0, _ in al.runs(near, t, 0.0, 10.0)]
        out.append(anomaly("loop", 2, t[a], t[b], "같은 곳을 다시 지남(고리)",
                           f"{t[b] - t[a]:.0f} s 동안 {al.clock_text(t[min(js)])}에 지난 길을 같은 방향으로 다시 지남, 한 바퀴 약 {lap:.0f} m; "
                           f"같은 지점을 {len(passes)}번 지남(" + ", ".join(al.clock_text(p) for p in passes[:6]) + ")",
                           "회전교차로를 돎(차로 파일이 순환 차로)이거나 같은 길을 되돌아옴", "medium", score=t[b] - t[a],
                           x=float(x[a]), y=float(y[a])))
    return out



# ---- what the logs explain, the recording's window, the yard ---------------------------------------

def explain_stops(anomalies, logs):
    """Unexplained stops during which drive_speed itself waited at a junction (its "turn <prefab>: wait at s"
    lines): kind junction_wait (severity 3) with the prefab, the vehicles it waited for, the "no gap" lines
    and the creeps. Changes the anomalies in place and returns them."""
    for a in anomalies:
        if a["kind"] != "unexplained_stop":
            continue
        w = al.junction_wait(logs.drive["events"], a["t0"] - 15.0, a["t1"] + 2.0)
        if not w:
            continue
        cars = ", ".join(w["vehicles"][:4]) + (f" 외 {len(w['vehicles']) - 4}대" if len(w["vehicles"]) > 4 else "")
        creep = f", 조금씩 나아감 {w['creeps']}번" + (f"(creep {w['creep_of'][0]} of {w['creep_of'][1]})" if w["creep_of"] else "") \
            if w["creeps"] or w["creep_of"] else ""
        a["kind"] = "junction_wait"
        a["severity"] = 3
        a["title"] = f"교차로에서 양보하며 섬(drive_speed, prefab {', '.join(w['prefabs'])})"
        a["evidence"] = (f"{a['t1'] - a['t0']:.1f} s 섬; 기다린 차 {len(w['vehicles'])}대({cars}), 기다림 줄 {w['waits']}개 중 "
                         f"\"no gap within 30 s\" {w['no_gap']}개{creep}"
                         + (f"; 속도 conflict {min(w['conflict_kmh']):.0f} km/h" if w["conflict_kmh"] else ""))
        a["cause"] = (f"drive_speed의 교차로 양보: 트럭의 길과 만나는 차({', '.join(w['meets']) or '어디서 오는지 줄에 없음'})가 트럭보다 먼저 지남"
                      + (f"; 다시 감: \"{w['went'][:90]}\"" if w["went"] else ""))
        a["confidence"] = "high"
        lines = [(t, b) for t, b in w["lines"] if a["t0"] - 15.0 <= t <= a["t1"] + 2.0]
        a["logs"] = [f"drive.log {al.clock_text(t, 3)} {b[:200]}" for t, b in (lines[:2] + lines[-2:] if len(lines) > 4 else lines)]
    return anomalies


def explain_emergencies(anomalies, sig, logs):
    """ACC emergencies drive.log names the cause of ("Speed set by emergency (stop_line)"): a stop line
    (drive_speed's own junction wait line or a stop point) suddenly close is no vehicle; the lines just before
    it say why the line came back. Changes the anomalies in place and returns them."""
    for a in anomalies:
        if a["kind"] != "acc_emergency":
            continue
        e = al.emergency_cause(logs.drive["events"], a["t0"])
        if not e:
            continue
        lead_id = sig.at("assist", "lead_id", a["t0"] + 0.1, 0.3, math.nan)
        gap0 = sig.at("assist", "lead_gap_m", a["t0"] + 0.1, 0.3)
        a0, a1 = sig.window("assist", a["t0"], a["t1"] + 0.1)
        target = float(np.nanmin(sig.f("assist", "accel_target_mps2")[a0:a1])) if a1 > a0 else math.nan
        before = [b for _, b in e["before"] if not b.startswith("speed=")]
        why = [b for b in before if "waiting again" in b or "wait at s" in b or b.startswith("Stop point")]
        gone = [(tb, b) for tb, b in e["after"] if " gone" in b or "Stop point cancelled" in b]
        if e["what"] == "stop_line":
            a["cause"] = (f"정지선이 {_fmt(gap0)} m 앞에 갑자기 생겨 ACC가 그 선(가상 앞차"
                          + (", 실제 앞차 아님" if lead_id == 0 else "") + f")에 비상 감속(목표 최소 {_fmt(target)} m/s²)"
                          + (f": \"{why[-1][:120]}\"" if why else "")
                          + (f"; {gone[0][0] - e['t']:.1f} s 뒤 \"{gone[0][1][:100]}\"" if gone else ""))
            a["title"] = "ACC 비상 모드(정지선)"
            a["stop_line"] = True
        else:
            a["cause"] = f"drive_speed: 비상({e['what']})" + (f"; \"{why[-1][:120]}\"" if why else "")
        a["confidence"] = "high"
        a["logs"] = [f"drive.log {al.clock_text(t, 3)} {b[:200]}" for t, b in e["before"] if not b.startswith("speed=")][-3:] + \
            [f"drive.log {al.clock_text(e['t'], 3)} {e['line'][:200]}"]
    return anomalies


def standing_before(sig, t, v_mps=0.3):
    """How long the truck had stood (|speed| under v_mps) up to t (0 when it moved at t)."""
    if not sig.has("vehicle"):
        return 0.0
    tt = sig.t("vehicle")
    i = int(np.searchsorted(tt, t, side="right"))
    if i == 0:
        return 0.0
    v = np.abs(np.nan_to_num(sig.f("vehicle", "speed")[:i], nan=0.0))
    moving = np.where(v >= v_mps)[0]
    if not len(moving):
        return float(t - tt[0])
    return float(t - tt[moving[-1]]) if moving[-1] < i - 1 else 0.0


def unknown_state_stops(sig, logs):
    """The planner holding a stop for a barrier or a light whose state it does not know (planner.log "Stop in
    force: ... (barrier state unknown)") while the truck stood there TH unknown_stand_s or longer with the
    assistance on: the stop that kept it standing."""
    out = []
    stops = logs.planner["stops"]
    for k, (t, d) in enumerate(stops):
        if d["kind"] == "none" or not d["unknown"]:
            continue
        t_end = stops[k + 1][0] if k + 1 < len(stops) else sig.end
        if not sig.has("vehicle"):
            continue
        a, b = sig.window("vehicle", t, t_end)
        tt = sig.t("vehicle")[a:b]
        stand = np.abs(np.nan_to_num(sig.f("vehicle", "speed")[a:b], nan=1.0)) < 0.3
        armed = _armed_mask(sig, tt)
        rr = al.runs(stand & armed, tt, TH["unknown_stand_s"], 0.5)
        if not rr:
            continue
        i0, i1 = max(rr, key=lambda r: tt[r[1]] - tt[r[0]])
        what = {"barrier": "차단기", "traffic_light": "신호"}.get(d["kind"], d["kind"])
        game = ""
        if d["kind"] == "barrier":
            near = nearest_semaphore(sig, 0.5 * (tt[i0] + tt[i1]), BARRIER_KIND)
            game = ("; 게임 SemaphoreState 기록 없음" if near is None else
                    f"; 게임 SemaphoreState: 앞범퍼에서 가장 가까운 차단기 {near[0]:.0f} m({BARRIER_STATES.get(near[1], near[1])})"
                    if math.isfinite(near[0]) else "; 게임 SemaphoreState에 차단기 없음")
        out.append(anomaly("stop_state_unknown", 2, tt[i0], tt[i1], f"상태를 모르는 {what}({d['key']})에 서서 기다림",
                           f"{tt[i1] - tt[i0]:.1f} s 섬(어시스트 켜짐); planner 정지 {al.clock_text(t)}부터 "
                           f"(처음 {d['ahead_m']:.0f} m 앞, {d['kmh']:.0f} km/h에서): \"{d['note']}\"{game}",
                           f"planner가 상태를 모르는 {what}에 서서 열리기를 기다림(상태를 모르면 서는 규칙)", "high",
                           logs=[f"planner.log {al.clock_text(t, 3)} {d['line'][:200]}"], score=float(tt[i1] - tt[i0])))
    return out


def nearest_semaphore(sig, t, kind):
    """(distance from the front bumper, state) of the nearest SemaphoreState entry of kind (2 barrier) at t;
    (inf, -1) when the message has none of that kind, None without a message."""
    i = sig.ragged_index("semaphores", t, 1.0) if sig.has("semaphores") else None
    x, y, yaw = sig.pose_at(t, 0.5)
    if i is None or not math.isfinite(x):
        return None
    front = sig.at("assist", "truck_front_m", t, 1.0)
    front = front if front > 0 else 5.3
    fx, fy = x + front * math.cos(yaw), y + front * math.sin(yaw)
    r = sig.ragged("semaphores", i, ("kind", "x", "y", "state"))
    best = (math.inf, -1)
    for k in range(len(r["kind"])):
        if int(r["kind"][k]) == kind:
            dist = math.hypot(r["x"][k] - fx, r["y"][k] - fy)
            if dist < best[0]:
                best = (dist, int(r["state"][k]))
    return best


def lane_path_mismatch(sig, logs):
    """drive_speed following a lane path the map provider does not have (the provider's followed and side
    paths of its last status line) for TH path_mismatch_s or longer while the assistance steers or holds
    the pedals: drive kept another lane file, e.g. an earlier session's."""
    statuses = logs.follow["status"]
    if not sig.has("assist") or not statuses:
        return []
    t = sig.t("assist")
    pid = np.nan_to_num(sig.f("assist", "lane_path_id")).astype(np.int64)
    on = _assist_on(sig, t)
    st_t = np.array([x[0] for x in statuses])
    ids = [al.provider_paths(statuses[k:k + 1], st_t[k])[0] for k in range(len(statuses))]
    k = np.searchsorted(st_t, t, side="right") - 1
    mismatch = np.array([bool(on[i] and pid[i] > 0 and k[i] >= 0 and int(pid[i]) not in ids[k[i]]) for i in range(len(t))])
    out = []
    for i0, i1 in al.runs(mismatch, t, TH["path_mismatch_s"], 1.0):
        drive_ids = sorted({int(x) for x in pid[i0:i1 + 1] if x > 0})
        revs = [f"path {p} revision {r}" for p, r in al.drive_path_revisions(logs.drive["events"], t[i0] - 5, t[i1] + 2) if p in drive_ids]
        _, st0 = al.provider_paths(statuses, t[i0])
        _, st1 = al.provider_paths(statuses, t[i1])
        ever = set()
        for ts, st in statuses:
            if ts <= t[i1]:
                ever |= {int(v) for v in (st.get("path_id"), st.get("left_path_id"), st.get("right_path_id")) if v is not None}
        unseen = [p for p in drive_ids if p not in ever]
        prov = f"provider path {st0.get('path_id')} revision {st0.get('revision')}" + \
            (f"–{st1.get('revision')}" if st1 is not st0 and st1.get("path_id") == st0.get("path_id") else
             (f" → path {st1.get('path_id')} revision {st1.get('revision')}" if st1 is not st0 else ""))
        cause = ("drive가 이 provider가 쓴 적 없는 path의 차로 파일을 따름: 지난 세션의 남은 차로 파일로 봄" if unseen else
                 "drive가 provider가 지난 path의 차로 파일을 붙듦")
        out.append(anomaly("lane_path_mismatch", 2, t[i0], t[i1], "drive가 provider와 다른 차로 파일을 따름",
                           f"{t[i1] - t[i0]:.1f} s; drive {', '.join(revs) if revs else 'path ' + ', '.join(map(str, drive_ids))}; {prov}",
                           cause, "high", score=float(t[i1] - t[i0]),
                           logs=[f"drive.log {al.clock_text(tl, 3)} {b[:200]}" for tl, b in logs.drive["events"]
                                 if t[i0] - 5 <= tl <= t[i1] + 2 and re.search(r"path \d+ revision \d+", b)][:3]))
        out[-1]["drive_paths"] = drive_ids
    return out


def in_bag(anomalies, start, end, pad_s=None):
    """The anomalies inside the recording's window (a log folder can cover several recordings; its log lines
    outside this one belong to another) and how many were outside."""
    pad = TH["bag_pad_s"] if pad_s is None else pad_s
    kept = [a for a in anomalies if a["t1"] >= start - pad and a["t0"] <= end + pad]
    return kept, len(anomalies) - len(kept)


# Findings that hold in a yard too: contacts and safety, the recording's health. The rest are road checks
# (lanes, routes, lane keeping, junctions, the planner's decisions) that a yard maneuver is not.
YARD_KINDS = ("collision", "damage", "emergency_brake", "contact", "near", "hard_decel", "hitch", "blocked", "teleport", "pause", "record_gap",
              "topic_gap", "relay_counter", "log_error", "state_age", "disengage")


def outside_yard(anomalies, windows, pad_s=None):
    """The anomalies without the road checks inside yard-mode sessions (windows: (start, end)); a lateral
    acceleration beyond what tires give stays (a hit). Returns (kept, dropped)."""
    pad = TH["yard_pad_s"] if pad_s is None else pad_s
    kept, dropped = [], []
    for a in anomalies:
        inside = any(w0 - pad <= a["t0"] and a["t1"] <= w1 + pad for w0, w1 in windows)
        stays = a["kind"] in YARD_KINDS or (a["kind"] == "lateral_accel" and a["severity"] == 1)
        (dropped if inside and not stays else kept).append(a)
    return kept, dropped



# ---- data and logs -------------------------------------------------------------------------------

def data_health(sig, logs):
    """Topic gaps outside pauses, recording gaps, state age, the relay's counters, log errors, and the
    recording's size per topic (returned as a table)."""
    out = []
    meta = sig.meta
    topics = meta.get("topics", [])
    paused_t = sig.t("vehicle")
    paused = sig.f("vehicle", "paused") if sig.has("vehicle") else np.zeros(0, dtype=bool)
    pause_runs = [(paused_t[a], paused_t[b]) for a, b in al.runs(paused, paused_t, 0.0, 1.0)] if len(paused_t) else []

    def in_pause(t0, t1):
        return any(a - 1.0 <= t1 and t0 <= b + 1.0 for a, b in pause_runs)
    all_times = []
    gaps_by_time = []
    for i, tp in enumerate(topics):
        key = f"topic_times/{i}"
        if key not in sig.d:
            continue
        tt = sig.d[key]
        all_times.append(tt)
        if len(tt) < 50:
            continue
        armed_only = tp["topic"].startswith("/ets2/drive/") and tp["topic"] != "/ets2/drive/state"
        dt = np.diff(tt)
        if armed_only:
            # drive_speed publishes these only while a session is armed (assist at 2 Hz in standby).
            inside = _assist_on(sig, tt[:-1]) & _assist_on(sig, tt[1:])
            dt_armed = dt[inside]
            med = float(np.median(dt_armed)) if len(dt_armed) > 20 else 0.0
        else:
            inside = np.ones(len(dt), dtype=bool)
            med = float(np.median(dt))
        if med <= 0 or med > 0.2:
            continue
        lim = max(TH["topic_gap_min_s"], TH["topic_gap_factor"] * med)
        for j in np.where((dt > lim) & inside)[0]:
            if in_pause(tt[j], tt[j + 1]) or tt[j] < sig.start + 5.0 or tt[j + 1] > sig.end - 2.0:
                continue
            gaps_by_time.append((tt[j], tt[j + 1], tp["topic"], dt[j], med))
    # Group gaps that overlap in time.
    gaps_by_time.sort()
    groups = []
    for g in gaps_by_time:
        if groups and g[0] <= groups[-1]["t1"] + 0.2:
            groups[-1]["t1"] = max(groups[-1]["t1"], g[1])
            groups[-1]["items"].append(g)
        else:
            groups.append({"t0": g[0], "t1": g[1], "items": [g]})
    for grp in groups:
        items = grp["items"]
        worst = max(items, key=lambda g: g[3])
        names = sorted({g[2] for g in items})
        armed = sig.armed_at(grp["t0"])
        out.append(anomaly("topic_gap", 4 if not armed else 3, grp["t0"], grp["t1"], f"토픽 공백({len(names)}개 토픽, {len(items)}번)",
                           f"가장 긴 {worst[2]} {worst[3]:.2f} s(평소 {worst[4] * 1000:.0f} ms); " + ", ".join(names[:6]) + ("…" if len(names) > 6 else "")
                           + ("; 어시스트 켜진 중" if armed else ""),
                           "게임·릴레이가 멈춤(로딩, 창 전환) 또는 기록 지연", "medium", score=worst[3], plot=False))
    # The truck jumping (the game moved it: a loaded save, a ferry, a teleport).
    if sig.has("pose"):
        pt = sig.t("pose")
        x, y = sig.f("pose", "x"), sig.f("pose", "y")
        step = np.hypot(np.diff(x), np.diff(y))
        for j in np.where(step > 50)[0]:
            out.append(anomaly("teleport", 4, pt[j], pt[j + 1], "트럭 위치가 뛰어넘음",
                               f"{step[j]:.0f} m를 {pt[j + 1] - pt[j]:.2f} s에 ({x[j]:.0f}, {y[j]:.0f}) → ({x[j + 1]:.0f}, {y[j + 1]:.0f})",
                               "게임에서 위치를 옮김(저장 불러오기·이동)", "high", score=0.0, plot=False))
    if all_times:
        merged = np.sort(np.concatenate(all_times))
        dt = np.diff(merged)
        for j in np.where(dt > TH["record_gap_s"])[0]:
            out.append(anomaly("record_gap", 4, merged[j], merged[j + 1], "기록 공백(모든 토픽)",
                               f"{dt[j]:.2f} s 동안 메시지 없음" + (" (일시정지 중)" if in_pause(merged[j], merged[j + 1]) else ""),
                               "기록기나 릴레이가 멈춤", "high", score=dt[j], plot=False))
    for a, b in pause_runs:
        if b - a >= 1.0:
            out.append(anomaly("pause", 4, a, b, "게임 일시정지", f"{b - a:.0f} s", "사용자가 일시정지(메뉴·지도)", "high",
                               score=0.0, plot=False))
    # State age: drive.log "Game state late" and the disengage samples.
    for t, body in logs.drive["events"]:
        if body.startswith("Game state late"):
            out.append(anomaly("state_age", 4, t, t, "게임 상태가 늦음(drive_speed)", body, "게임이 멈춤(일시정지 직전 등)", "high",
                               logs=[f"drive.log {al.clock_text(t, 3)} {body}"], plot=False))
    for e in logs.disengage:
        ages = [h.get("state_age_ms", 0) for h in e.get("history", [])]
        if ages and max(ages) > TH["state_age_ms"]:
            t = e.get("_t", math.nan)
            out.append(anomaly("state_age", 4, t, t, "해제 직전 상태 나이 큼",
                               f"최대 {max(ages):.0f} ms(기준 {TH['state_age_ms']:.0f} ms), 해제 이유 {e.get('reason')}", "게임이 멈춤",
                               "medium", plot=False))
    # Relay counters (diagnostics) that went up.
    if sig.has("diag"):
        t = sig.t("diag")
        for k, what in (("rejected_commands", "거절된 명령"), ("stale_commands", "늦은 명령"), ("queue_dropped", "큐에서 버림"),
                        ("state_dropped", "상태 버림"), ("rejected_signal_presses", "거절된 깜빡이 누름"),
                        ("rejected_activate_presses", "거절된 activate 누름"), ("slow_publishes", "느린 발행")):
            if f"diag/{k}" not in sig.d:
                continue
            v = sig.f("diag", k)
            ok = np.isfinite(v)
            if ok.sum() < 2:
                continue
            inc = np.diff(v[ok])
            for j in np.where(inc > 0)[0]:
                out.append(anomaly("relay_counter", 4, t[ok][j], t[ok][j + 1], f"릴레이 {what} 늘어남",
                                   f"{v[ok][j]:.0f} → {v[ok][j + 1]:.0f}", "릴레이 진단", "high", score=float(inc[j]), plot=False))
    # Log errors.
    for t, body in logs.param:
        out.append(anomaly("log_error", 4, t, t, "실행 중 설정 실패(param.log)", body[:160], "런처의 ros2 param set이 노드를 못 찾음",
                           "high", logs=[f"param.log {al.clock_text(t, 3)} {body[:160]}"], plot=False))
    for t, body in logs.follow["other"]:
        if "unreadable" in body or "error" in body.lower() or "exception" in body.lower():
            out.append(anomaly("log_error", 4, t, t, "provider 오류 줄", body[:160], "provider", "high",
                               logs=[f"follow.log {al.clock_text(t, 3)} {body[:160]}"], plot=False))
    for t, body in logs.drive["events"]:
        if re.search(r"(?<!heading )error|exception|refused|failed", body, re.I):
            out.append(anomaly("log_error", 4, t, t, "drive_speed 오류 줄", body[:160], "drive_speed", "high",
                               logs=[f"drive.log {al.clock_text(t, 3)} {body[:160]}"], plot=False))
    return out


def sizes(sig):
    """The recording's bytes per topic: rows (topic, type, count, MB, share, Hz, bytes per message) sorted
    by size, the total MB per minute, the file's MB per minute."""
    meta = sig.meta
    topics = meta.get("topics", [])
    total = sum(tp["bytes"] for tp in topics) or 1
    dur = max(1e-9, sig.end - sig.start)
    rows = []
    for tp in topics:
        rows.append({"topic": tp["topic"], "type": tp["type"], "count": tp["count"], "mb": tp["bytes"] / 1e6,
                     "share": tp["bytes"] / total, "hz": tp["count"] / dur, "bytes_per_msg": tp["bytes"] / max(1, tp["count"])})
    rows.sort(key=lambda r: -r["mb"])
    return rows, total / 1e6 / (dur / 60), meta.get("file_bytes", 0) / 1e6 / (dur / 60)
