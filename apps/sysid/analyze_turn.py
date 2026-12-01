"""Analyze a turn_test.py run: articulated kinematics, low-speed steering, reversing and creep.

Usage: py -3 analyze_turn.py bridge/recordings/turn-<time>
Writes turn_summary.json next to frames.jsonl and prints the sections and a comparison table
with docs/29, the LCC fit (apps/control/matlab/lcc) and research/junction_turn.

All rates come from the logged poses (central differences over +-0.1 s): yaw rates from the
unwrapped headings, velocities from the world positions turned into each body's frame. The
SDK's angular velocity is not used (docs/29: it read low with a trailer).

- Coupling: the fifth-wheel point in the truck frame and the kingpin in the trailer frame by
  least squares over all connected frames (the one point both bodies share).
- Truck: the rear point P without lateral velocity (z_P), L1 = tan(delta)/kappa per steady turn
  (delta: harmonic mean of the front wheels' tangents) and L1(delta) = L1_0 + k*delta^2.
- Trailer: the point without lateral velocity (z_T); c = fifth wheel - z_P, L2 = z_T - kingpin
  ("direct"); the steady relation sin(g) = kappa*(L2 + c*cos(g)) over steady turns ("steady");
  simulated hitch angle against the measured one over all forward turns and S-curves
  ("transient", scipy least squares; the model the predictions use) and over the reversing
  phases ("reverse").
- Steering: d(eff)/dt = a*u(t-d) - c*eff per speed band, the fastest applied-steering rate, the
  delay after a command reversal, the applied steering at full command.
- Reversing: the hitch angle's growth per metre with straight wheels (ln|tan(g/2)| against
  distance: slope 1/L), and the time to 10/20 deg after a steering step, against the model.
- Creep: the speed D and R settle at without pedals.
Frames of aborted step attempts, from the background window and paused frames are left out.
"""
import json, math, sys
from pathlib import Path

import numpy as np

import turn_model as tm
from sysid_drive import Geometry, lift_down

DEC = 3  # every 3rd frame (20 Hz) for the simulated-hitch fits

# Values this run is compared with (value, where it comes from).
REFERENCE = {
    "L1": ("3.158 geometric (tag up); 3.13 at 20 km/h from heading rate", "docs/29 + LCC re-analysis"),
    "L1_junction": ("3.158, dL 0 below 25 km/h (assumed)", "research/junction_turn"),
    "c": (0.478, "LCC fit (apps/control/matlab/lcc/README.md)"),
    "L2": (7.851, "LCC fit; docs/29 first-order lag ~8.0"),
    "steer_limit": (0.94, "research/junction_turn (assumed)"),
    "delay_frames": (3, "research/junction_turn (measured at highway speed)"),
    "wheel_per_eff": (0.7087, "docs/29 (standstill); 0.70 in parameters.hpp"),
    "plant": ("standstill a 0.650 c 0; 20 km/h a 0.570 c 0.939", "docs/31 VirtualEps table"),
}
JUNCTION = {"c": 0.478, "L2": 7.851}


# ---- data ---------------------------------------------------------------------------------

def _num(v):
    return np.nan if v is None else float(v)


def cdiff(t, y, k=6):
    """Central difference over +-k frames; NaN at the ends and across gaps."""
    d = np.full(len(y), np.nan)
    if len(y) > 2 * k:
        dt = t[2 * k:] - t[:-2 * k]
        ok = (dt > 1e-4) & (dt < 2 * k * 0.05)
        d[k:-k] = np.where(ok, (y[2 * k:] - y[:-2 * k]) / np.where(ok, dt, 1.0), np.nan)
    return d


def unwrap_nan(a):
    out = a.copy()
    ok = ~np.isnan(a)
    if ok.any():
        out[ok] = np.unwrap(a[ok])
    return out


class Track:
    """Per-frame arrays of a run (all frames; `use` marks the final attempts in the foreground)."""

    def __init__(self, rows, truck_config=None):
        self.rows = rows
        n = len(rows)
        self.t = np.array([r["sim_us"] for r in rows], float) / 1e6
        self.phase = [r["phase"] for r in rows]
        last = {}
        for r in rows:
            last[r["phase"]] = max(last.get(r["phase"], 0), r.get("attempt", 0))
        self.use = np.array([r.get("attempt", 0) == last[r["phase"]] and r.get("focus", True) and not r.get("paused")
                             for r in rows])
        pos = [r.get("pos") or (None, None, None) for r in rows]
        rot = [r.get("rot") or (None,) for r in rows]
        tps = [tm.trailer_placement(r) for r in rows]
        self.x = np.array([_num(p[0]) for p in pos])
        self.z = np.array([_num(p[2]) for p in pos])
        self.psi = unwrap_nan(np.array([_num(q[0]) for q in rot]) * 2 * math.pi)
        self.xt = np.array([_num(tp["position_m"][0]) if tp else np.nan for tp in tps])
        self.zt = np.array([_num(tp["position_m"][2]) if tp else np.nan for tp in tps])
        self.psit = unwrap_nan(np.array([_num(tp["euler_rotations"][0]) if tp else np.nan for tp in tps]) * 2 * math.pi)
        self.hitch = np.array([_num(tm.hitch_angle(r)) for r in rows])
        self.eff = np.array([_num(r.get("eff_steer")) for r in rows])
        self.cmd = np.array([_num(r.get("cmd_steer")) for r in rows])
        w0 = np.array([_num(r.get("w0")) for r in rows]) * 2 * math.pi
        w1 = np.array([_num(r.get("w1")) for r in rows]) * 2 * math.pi
        self.wheel_mean = (w0 + w1) / 2
        ta, tb = np.tan(w0), np.tan(w1)
        prod = ta * tb
        with np.errstate(divide="ignore", invalid="ignore"):
            self.delta = np.where(prod > 0, np.arctan(2 * prod / (ta + tb)), np.arctan((ta + tb) / 2))
        self.gear = [r.get("gear") for r in rows]
        self.r = cdiff(self.t, self.psi)
        self.rt = cdiff(self.t, self.psit)
        vx, vz = cdiff(self.t, self.x), cdiff(self.t, self.z)
        vxt, vzt = cdiff(self.t, self.xt), cdiff(self.t, self.zt)
        s, c = np.sin(self.psi), np.cos(self.psi)
        st, ct = np.sin(self.psit), np.cos(self.psit)
        self.vf = -vx * s - vz * c           # forward speed (signed)
        self.vr = vx * c - vz * s            # the truck origin's velocity to the right
        self.vrt = vxt * ct - vzt * st       # the trailer origin's velocity to the right
        self.gdot = self.r - self.rt
        step = np.hypot(np.diff(self.x, prepend=self.x[:1]), np.diff(self.z, prepend=self.z[:1]))
        self.path = np.nancumsum(np.where(np.isfinite(step) & (step < 2.0), step, 0.0))
        self.geometry = Geometry(truck_config) if truck_config else None
        self.lift = [bool(lift_down(r)) for r in rows]
        self.n = n

    def phases(self, prefix):
        """{phase: indices} of the used frames of phases starting with prefix, in run order."""
        out = {}
        for i, (p, u) in enumerate(zip(self.phase, self.use)):
            if u and p.startswith(prefix):
                out.setdefault(p, []).append(i)
        return {p: np.array(ix) for p, ix in out.items()}

    def rear_z(self, i):
        return self.geometry.rear_z(self.lift[i]) if self.geometry else None


def zero_slip_point(v_right, rate, sel):
    """Local z of the centreline point without lateral velocity: v_right + rate * z = 0 (LS)."""
    m = sel & np.isfinite(v_right) & np.isfinite(rate) & (np.abs(rate) > 0.01)
    if m.sum() < 10:
        return None
    return float(-np.sum(v_right[m] * rate[m]) / np.sum(rate[m] ** 2))


# ---- coupling -----------------------------------------------------------------------------

def coupling(tr, configs, truck_config):
    """The shared point of the two bodies: truck-frame (x, z) and trailer-frame (x, z)."""
    m = (np.isfinite(tr.x) & np.isfinite(tr.xt) & np.isfinite(tr.psi) & np.isfinite(tr.psit) & np.isfinite(tr.hitch))
    idx = np.nonzero(m)[0][::DEC]
    trailer = tm.TrailerGeometry(configs)
    out = {"config_fifth_wheel_z": tm.truck_hook_z(truck_config), "config_kingpin_z": trailer.kingpin_z, "frames": int(len(idx))}
    if len(idx) < 50:
        return out
    hitch_std = float(np.degrees(np.std(tr.hitch[idx])))
    out["hitch_std_deg"] = round(hitch_std, 1)
    if hitch_std < 3.0:
        out["note"] = "too little articulation to separate the two points"
        return out
    p, pt = tr.psi[idx], tr.psit[idx]
    A = np.zeros((2 * len(idx), 4))
    A[0::2] = np.column_stack([np.cos(p), np.sin(p), -np.cos(pt), -np.sin(pt)])
    A[1::2] = np.column_stack([-np.sin(p), np.cos(p), np.sin(pt), -np.cos(pt)])
    b = np.empty(2 * len(idx))
    b[0::2] = tr.xt[idx] - tr.x[idx]
    b[1::2] = tr.zt[idx] - tr.z[idx]
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    out.update({"fifth_wheel_x": round(float(sol[0]), 4), "fifth_wheel_z": round(float(sol[1]), 4),
                "kingpin_x": round(float(sol[2]), 4), "kingpin_z": round(float(sol[3]), 4),
                "rms_m": round(float(np.sqrt(np.mean((A @ sol - b) ** 2))), 4)})
    return out


# ---- turns --------------------------------------------------------------------------------

def parse_turn(name):
    _, kmh, eff = name.split(":")
    return float(kmh), float(eff)


def extrapolate(dist, g):
    """The settled hitch angle of a turn that has not quite settled: g(s) = g_inf + A*exp(-s/D)
    fitted to the approach (frames past 85 % of the final angle). (g_inf, D) or None."""
    ok = np.isfinite(g) & np.isfinite(dist)
    dist, g = dist[ok], g[ok]
    if len(g) < 60 or abs(g[-1]) < math.radians(2):
        return None
    m = np.abs(g) >= 0.85 * abs(g[-1])
    first = np.nonzero(m)[0][0]
    s, y = dist[first:] - dist[first], g[first:]
    if len(s) < 30 or s[-1] < 8.0:
        return None
    try:
        from scipy.optimize import curve_fit
        p, _ = curve_fit(lambda s, gi, A, D: gi + A * np.exp(-s / D), s, y, p0=(y[-1], y[0] - y[-1], max(3.0, s[-1] / 3)),
                         maxfev=5000)
    except Exception:
        return None
    gi, _, D = p
    if not 0.5 < D < 80.0 or abs(gi - y[-1]) > math.radians(5):
        return None
    return float(gi), float(D)


def turns(tr, results):
    reasons = {x["phase"]: x.get("reason") for x in results}
    out = []
    for name, ix in tr.phases("turn:").items():
        kmh, eff_nominal = parse_turn(name)
        w = ix[tr.t[ix] >= tr.t[ix[-1]] - tm.STEADY_WINDOW_S]
        win = [(tr.t[i], tr.hitch[i], tr.eff[i]) for i in w if np.isfinite(tr.hitch[i])]
        sel = np.zeros(tr.n, bool)
        sel[w] = True
        v, r = float(np.nanmean(tr.vf[w])), float(np.nanmean(tr.r[w]))
        d, g = float(np.nanmean(tr.delta[w])), float(np.nanmean(tr.hitch[w]))
        kappa = r / v if abs(v) > 0.1 else float("nan")
        zP, zT = zero_slip_point(tr.vr, tr.r, sel), zero_slip_point(tr.vrt, tr.rt, sel)
        effs = tr.eff[w]
        ext = extrapolate(tr.path[ix], tr.hitch[ix])
        item = {"phase": name, "kmh_nominal": kmh, "eff_nominal": eff_nominal, "reason": reasons.get(name),
                "steady": bool(tm.is_steady(win)), "eff_steady": bool(np.nanmax(effs) - np.nanmin(effs) <= tm.STEADY_EFF_SPAN),
                "kmh": round(v * 3.6, 2), "eff": round(float(np.nanmean(effs)), 4), "delta": round(d, 5),
                "wheel_mean": round(float(np.nanmean(tr.wheel_mean[w])), 5), "yaw_rate": round(r, 5),
                "kappa": round(kappa, 6), "R_P": round(1 / kappa, 3) if kappa else None, "hitch_deg": round(math.degrees(g), 3),
                "hitch_end_deg": round(float(np.degrees(tr.hitch[ix][-1])), 3),
                "hitch_extrapolated_deg": round(math.degrees(ext[0]), 3) if ext else None,
                "approach_m": round(ext[1], 2) if ext else None,
                "hitch_peak_deg": round(float(np.degrees(np.nanmax(np.abs(tr.hitch[ix])))), 2),
                "ay": round(v * r, 3), "z_P": None if zP is None else round(zP, 4), "z_T": None if zT is None else round(zT, 4),
                "L1": round(math.tan(d) / kappa, 4) if kappa and abs(d) > 0.01 else None}
        if tr.geometry and zP is not None:
            item["L1_from_zP"] = round(zP - tr.geometry.front, 4)
        out.append(item)
    return out


def fit_L1(items):
    """L1 = L1_0 + k*delta^2 over turns with steady steering (L1_0 alone without a spread of angles)."""
    use = [x for x in items if x["L1"] and x["eff_steady"]]
    if not use:
        return None
    d = np.array([x["delta"] for x in use])
    L = np.array([x["L1"] for x in use])
    if np.ptp(np.abs(d)) > 0.1 and len(use) >= 3:
        X = np.column_stack([np.ones_like(d), d ** 2])
        (L0, k), *_ = np.linalg.lstsq(X, L, rcond=None)
        res = L - X @ np.array([L0, k])
    else:
        L0, k, res = float(np.mean(L)), 0.0, L - np.mean(L)
    return {"L1_0": round(float(L0), 4), "k_per_rad2": round(float(k), 4), "turns": len(use),
            "rms_m": round(float(np.sqrt(np.mean(res ** 2))), 4),
            "range": [round(float(L.min()), 4), round(float(L.max()), 4)]}


def L1_of(fit, delta):
    return fit["L1_0"] + fit["k_per_rad2"] * delta ** 2


def at_limit(item, max_deg):
    peak = item["hitch_peak_deg"]
    return (item["reason"] == "hitch limit" or peak >= tm.TURN_HITCH_LIMIT_DEG - 1
            or (max_deg is not None and peak >= max_deg - 3))


def fit_steady(items, c_fixed=None):
    """sin(g) = kappa*L2 + kappa*cos(g)*c over the settled angles of turns below the articulation
    limit (left and right folded together). Both parameters only from three or more turns
    with different curvatures (at one curvature only L2 + c*cos(g) shows)."""
    if not items:
        return None
    k = np.array([x["kappa"] for x in items])
    g = np.radians([x["hitch_settled_deg"] for x in items]) * np.sign(k)
    k = np.abs(k)
    out = {"turns": len(items)}
    if c_fixed is not None:
        L2 = float(np.sum(k * (np.sin(g) - k * c_fixed * np.cos(g))) / np.sum(k ** 2))
        out.update({"L2_with_direct_c": round(L2, 4), "c_direct": round(c_fixed, 4)})
    if len(items) >= 3 and np.ptp(k) > 0.2 * k.max() and np.ptp(g) > math.radians(10):
        X = np.column_stack([k, k * np.cos(g)])
        (L2, c), *_ = np.linalg.lstsq(X, np.sin(g), rcond=None)
        out.update({"L2": round(float(L2), 4), "c": round(float(c), 4),
                    "rms_deg": round(float(np.degrees(np.sqrt(np.mean((X @ np.array([L2, c]) - np.sin(g)) ** 2)))), 3)})
    return out


# ---- simulated hitch fits -----------------------------------------------------------------

class Segment:
    def __init__(self, tr, ix, name, gmax=None):
        ix = ix[np.isfinite(tr.vf[ix]) & np.isfinite(tr.r[ix]) & np.isfinite(tr.hitch[ix])]
        if gmax is not None:
            over = np.nonzero(np.abs(tr.hitch[ix]) > gmax)[0]
            if len(over):
                ix = ix[:over[0]]
        ix = ix[::DEC]
        self.name, self.ix = name, ix
        self.t, self.v, self.r, self.g = tr.t[ix], tr.vf[ix], tr.r[ix], tr.hitch[ix]

    def __len__(self):
        return len(self.ix)

    def simulate(self, c, L2, r=None):
        return np.array(tm.simulate_hitch(self.t, self.v, self.r if r is None else r, self.g[0], c, L2))


def fit_segments(segments, c0, L20):
    segments = [sg for sg in segments if len(sg) > 20]
    if not segments:
        return None
    try:
        from scipy.optimize import least_squares
    except ImportError:
        return {"note": "scipy missing"}

    def resid(p):
        return np.concatenate([sg.simulate(p[0], p[1]) - sg.g for sg in segments])
    res = least_squares(resid, [c0, L20], bounds=([-3.0, 2.0], [3.0, 20.0]), x_scale=[0.5, 1.0])
    rms = float(np.degrees(np.sqrt(np.mean(res.fun ** 2))))
    return {"c": round(float(res.x[0]), 4), "L2": round(float(res.x[1]), 4), "rms_deg": round(rms, 3),
            "segments": len(segments), "samples": int(sum(len(sg) for sg in segments))}


def regress_rate(tr, sel):
    """(gdot - r) = (c/L2) * r*cos(g) - (1/L2) * v*sin(g) by least squares over the selected frames."""
    m = sel & np.isfinite(tr.gdot) & np.isfinite(tr.r) & np.isfinite(tr.vf) & np.isfinite(tr.hitch)
    if m.sum() < 50:
        return None
    X = np.column_stack([tr.r[m] * np.cos(tr.hitch[m]), -tr.vf[m] * np.sin(tr.hitch[m])])
    (p1, p2), *_ = np.linalg.lstsq(X, tr.gdot[m] - tr.r[m], rcond=None)
    if p2 <= 0:
        return {"frames": int(m.sum()), "note": "non-positive 1/L2"}
    return {"L2": round(float(1 / p2), 4), "c": round(float(p1 / p2), 4), "frames": int(m.sum())}


# ---- steering -----------------------------------------------------------------------------

BANDS = (("standstill", -0.3, 0.3), ("5 km/h", 3.5, 6.5), ("10 km/h", 8.5, 11.5), ("15 km/h", 13.5, 16.5),
         ("reverse 3 km/h", -4.5, -1.5))


def steering(tr, limit):
    out = {"plant": {}}
    t, e, u, v = tr.t, tr.eff, tr.cmd, tr.vf * 3.6
    de, dt = np.diff(e), np.diff(t)
    ok = (dt > 0.005) & (dt < 0.1) & tr.use[1:] & tr.use[:-1] & (np.abs(e[:-1]) < 0.97 * limit)
    for name, lo, hi in BANDS:
        best = None
        for d in range(7):
            idx = np.arange(d, len(de))
            m = ok[idx] & (v[idx] > lo) & (v[idx] < hi) & np.isfinite(u[idx - d]) & np.isfinite(e[idx])
            if m.sum() < 60 or np.nanstd(u[idx - d][m]) < 0.05:
                continue
            y = de[idx][m] / dt[idx][m]
            X = np.column_stack([u[idx - d][m], -e[idx][m]])
            coef = np.linalg.lstsq(X, y, rcond=None)[0]
            r2 = 1 - np.sum((X @ coef - y) ** 2) / np.sum((y - y.mean()) ** 2)
            if best is None or r2 > best["r2"]:
                best = {"delay_frames": d, "a": round(float(coef[0]), 4), "c": round(float(coef[1]), 4),
                        "r2": round(float(r2), 4), "n": int(m.sum())}
        if best:
            out["plant"][name] = best
    # The fastest applied-steering rate and the delay after a command reversal (S-curves).
    rates, delays = [], []
    for name, ix in tr.phases("scurve:").items():
        rate = cdiff(t, e, 2)[ix]
        rates.append(float(np.nanmax(np.abs(rate))))
        for j in range(1, len(ix)):
            a, b = ix[j - 1], ix[j]
            if u[a] * u[b] < 0:
                sign = np.sign(u[b])
                later = ix[j:]
                step = np.diff(e[later])
                hit = np.nonzero(np.sign(step) == sign)[0]
                if len(hit):
                    # Same convention as the plant's d: 0 when the next frame already moves the new way.
                    delays.append(float(t[later[hit[0]]] - t[b]))
    if rates:
        out["max_rate_eff_per_s"] = round(max(rates), 4)
        out["max_rate_wheel_rad_s"] = round(max(rates) * REFERENCE["wheel_per_eff"][0], 4)
    if delays:
        out["reversal_delay_s"] = round(float(np.median(delays)), 4)
        out["reversal_delay_frames"] = round(float(np.median(delays)) * 60, 2)
        out["reversals"] = len(delays)
    # Applied steering at full command (held at least 3 s: not the S-curves' half cycles) and the largest seen.
    full = []
    i = 0
    while i < tr.n:
        if tr.use[i] and np.isfinite(u[i]) and abs(u[i]) >= 0.999:
            j = i
            while j + 1 < tr.n and abs(u[j + 1]) >= 0.999 and np.sign(u[j + 1]) == np.sign(u[i]):
                j += 1
            if t[j] - t[i] >= 3.0:
                last = np.arange(i, j + 1)[t[i:j + 1] >= t[j] - 0.5]
                full.append({"phase": tr.phase[j], "kmh": round(float(np.nanmean(v[last])), 2),
                             "eff": round(float(np.nanmean(e[last])), 4), "wheel_rad": round(float(np.nanmean(tr.wheel_mean[last])), 4),
                             "seconds": round(float(t[j] - t[i]), 2)})
            i = j + 1
        else:
            i += 1
    out["full_command"] = full
    out["max_abs_eff"] = round(float(np.nanmax(np.abs(e[tr.use]))), 4) if tr.use.any() else None
    # Wheel angle per applied unit: the two wheels' mean (docs/29's 0.7087) and the bicycle-model
    # angle (harmonic mean of tangents, smaller with Ackermann at large angles).
    for key, wheel in (("wheel_per_eff", tr.wheel_mean), ("delta_per_eff", tr.delta)):
        m = tr.use & (np.abs(e) > 0.05) & np.isfinite(wheel)
        if m.sum() > 20:
            out[key] = round(float(np.sum(wheel[m] * e[m]) / np.sum(e[m] ** 2)), 4)
            big = m & (np.abs(e) > 0.6)
            if big.sum() > 20:
                out[key + "_above_0.6"] = round(float(np.sum(wheel[big] * e[big]) / np.sum(e[big] ** 2)), 4)
    return out


# ---- creep, articulation, reversing --------------------------------------------------------

def creep(tr):
    out = {}
    for name, ix in tr.phases("creep:").items():
        v = tr.vf[ix]
        t = tr.t[ix] - tr.t[ix[0]]
        tail = np.isfinite(v) & (t >= t[-1] - 3.0)
        plateau = float(np.median(v[tail])) if tail.any() else float("nan")
        reach = np.nonzero(np.abs(v) >= 0.9 * abs(plateau))[0] if abs(plateau) > 0.05 else []
        out[name] = {"plateau_kmh": round(plateau * 3.6, 3), "moves": bool(abs(plateau) > 0.05),
                     "t90_s": round(float(t[reach[0]]), 2) if len(reach) else None,
                     "distance_m": round(float(tr.path[ix[-1]] - tr.path[ix[0]]), 2), "seconds": round(float(t[-1]), 2),
                     "gears": sorted({g for g in (tr.gear[i] for i in ix) if g is not None})}
    return out


def articulation(tr, results):
    reasons = {x["phase"]: x.get("reason") for x in results}
    out = {}
    for name, ix in tr.phases("max_artic:").items():
        g = np.abs(tr.hitch[ix])
        tail = tr.t[ix] >= tr.t[ix[-1]] - tm.PLATEAU_S
        out[name] = {"max_deg": round(float(np.degrees(np.nanmax(g))), 2), "end_deg": round(float(np.degrees(g[-1])), 2),
                     "rise_last_4s_deg": round(float(np.degrees(g[-1] - np.nanmin(g[tail]))), 3),
                     "kmh": round(float(np.nanmean(tr.vf[ix])) * 3.6, 2), "reason": reasons.get(name),
                     "distance_m": round(float(tr.path[ix[-1]] - tr.path[ix[0]]), 2)}
    return out


def first_time(t, g, deg):
    hit = np.nonzero(np.abs(g) >= math.radians(deg))[0]
    return round(float(t[hit[0]] - t[0]), 2) if len(hit) else None


def reverse_straight(tr, model):
    out = []
    for name, ix in tr.phases("rev_straight:").items():
        sg = Segment(tr, ix, name)
        if len(sg) < 10:
            continue
        dist = tr.path[ix] - tr.path[ix[0]]
        g = tr.hitch[ix]
        m = np.isfinite(g) & (np.abs(g) > math.radians(1.5)) & (np.abs(g) < math.radians(14.5))
        item = {"phase": name, "kmh": round(float(np.nanmean(tr.vf[ix])) * 3.6, 2),
                "yaw_rate_deg_s": round(float(np.degrees(np.nanmean(np.abs(tr.r[ix])))), 3),
                "hitch_start_deg": round(float(np.degrees(g[0])), 3), "hitch_end_deg": round(float(np.degrees(g[-1])), 2),
                "distance_m": round(float(dist[-1]), 2), "t15_s": first_time(tr.t[ix], g, 15.0)}
        if m.sum() > 10:
            slope, icept = np.polyfit(dist[m], np.log(np.abs(np.tan(g[m] / 2))), 1)
            if slope > 0:
                L = 1 / slope
                item.update({"growth_L_m": round(float(L), 3), "doubling_m": round(float(L * math.log(2)), 3),
                             "time_constant_s": round(float(L / max(1e-3, abs(np.nanmean(tr.vf[ix])))), 2)})
        if model:
            sim = sg.simulate(model["c"], model["L2"])
            item.update({"model_hitch_end_deg": round(float(np.degrees(sim[-1])), 2),
                         "model_t15_s": first_time(sg.t, sim, 15.0),
                         "model_rms_deg": round(float(np.degrees(np.sqrt(np.mean((sim - sg.g) ** 2)))), 3)})
        out.append(item)
    return out


def reverse_steps(tr, model, L1fit):
    out = []
    steps = tr.phases("rev_step:")
    leads = tr.phases("rev_lead:")
    for name, ix in steps.items():
        tag = name.split(":", 1)[1]
        whole = np.concatenate([leads.get(f"rev_lead:{tag}", np.array([], int)), ix])
        late = ix[tr.t[ix] >= tr.t[ix[0]] + 1.0]
        if len(late) < 5:
            late = ix
        v, r, d = float(np.nanmean(tr.vf[late])), float(np.nanmean(tr.r[late])), float(np.nanmean(tr.delta[late]))
        g = tr.hitch[ix]
        item = {"phase": name, "eff": round(float(np.nanmean(tr.eff[late])), 4), "delta": round(d, 5),
                "kmh": round(v * 3.6, 2), "yaw_rate": round(r, 5), "L1_reverse": round(v * math.tan(d) / r, 4) if abs(r) > 1e-3 else None,
                "hitch_end_deg": round(float(np.degrees(g[-1])), 2), "t10_s": first_time(tr.t[ix], g, 10.0),
                "t20_s": first_time(tr.t[ix], g, 20.0)}
        if model:
            sg = Segment(tr, whole, name)
            start = np.searchsorted(sg.t, tr.t[ix[0]])
            sim = sg.simulate(model["c"], model["L2"])
            item["model_rms_deg"] = round(float(np.degrees(np.sqrt(np.mean((sim - sg.g) ** 2)))), 3)
            item["model_t10_s"] = first_time(sg.t[start:], sim[start:], 10.0)
            item["model_t20_s"] = first_time(sg.t[start:], sim[start:], 20.0)
            if L1fit:
                delta = tr.delta[sg.ix]
                r_pred = sg.v * np.tan(np.nan_to_num(delta)) / np.array([L1_of(L1fit, x) for x in np.nan_to_num(delta)])
                sim2 = sg.simulate(model["c"], model["L2"], r=r_pred)
                item["model_from_wheel_t20_s"] = first_time(sg.t[start:], sim2[start:], 20.0)
                item["model_from_wheel_rms_deg"] = round(float(np.degrees(np.sqrt(np.mean((sim2 - sg.g) ** 2)))), 3)
        out.append(item)
    return out


# ---- everything ---------------------------------------------------------------------------

def analyze(rows, truck_config=None, configs=None, results=None):
    run = results if isinstance(results, dict) else {}
    results = run.get("results", []) if run else (results or [])
    tr = Track(rows, truck_config)
    out = {"frames": int(tr.use.sum()), "start": run.get("start"), "gear_used": run.get("gear_used"),
           "moving_engine_gear": run.get("moving_engine_gear")}
    trailer = tm.TrailerGeometry(configs)
    out["coupling"] = cp = coupling(tr, configs, truck_config)
    out["articulation"] = art = articulation(tr, results)
    max_deg = max((x["max_deg"] for x in art.values()), default=None)
    out["turns"] = items = turns(tr, results)
    out["L1_fit"] = L1fit = fit_L1(items)
    # Direct: the fifth wheel (or the configuration's) behind the truck's no-slip point, the
    # trailer's no-slip point behind the kingpin.
    fifth = cp.get("fifth_wheel_z", cp.get("config_fifth_wheel_z"))
    kingpin = cp.get("kingpin_z", cp.get("config_kingpin_z"))
    zP = [x["z_P"] for x in items if x["z_P"] is not None and x["eff_steady"]]
    zT = [x["z_T"] for x in items if x["z_T"] is not None and x["eff_steady"] and x["hitch_peak_deg"] < tm.TURN_HITCH_LIMIT_DEG - 1]
    direct = {}
    if fifth is not None and zP:
        direct["z_P"] = round(float(np.median(zP)), 4)
        direct["c"] = round(fifth - direct["z_P"], 4)
    if fifth is not None and tr.geometry:  # the LCC's definition: behind the configured rear reference (drive axle)
        direct["c_from_rear_reference"] = round(fifth - tr.rear_z(0), 4)
    if kingpin is not None and zT:
        direct["z_T"] = round(float(np.median(zT)), 4)
        direct["L2"] = round(direct["z_T"] - kingpin, 4)
    out["direct"] = direct
    for x in items:  # the settled angle: extrapolated from the approach, else the steady window's mean
        # A circle too tight for a steady trailer (junction_turn's values decide) only settles
        # where the trailer meets the cab, also when the max block did not run.
        tight = x["kappa"] == x["kappa"] and tm.steady_hitch(x["kappa"], JUNCTION["c"], JUNCTION["L2"]) is None
        x["at_limit"] = at_limit(x, max_deg) or tight
        settled = x["hitch_extrapolated_deg"] if x["hitch_extrapolated_deg"] is not None else x["hitch_deg"] if x["steady"] else None
        x["hitch_settled_deg"] = None if x["at_limit"] else settled
    steady = [x for x in items if x["hitch_settled_deg"] is not None and abs(x["hitch_settled_deg"]) > 2]
    out["steady_fit"] = fit_steady(steady, direct.get("c"))
    gmax = math.radians((max_deg - 5) if max_deg else 75.0)
    fwd = [Segment(tr, ix, p, gmax) for pre in ("turn:", "scurve:", "max_artic:") for p, ix in tr.phases(pre).items()]
    c0 = direct.get("c", JUNCTION["c"])
    L20 = direct.get("L2", JUNCTION["L2"])
    out["transient_fit"] = fit_segments(fwd, c0, L20)
    rev = [Segment(tr, ix, p) for p, ix in tr.phases("rev_straight:").items()]
    leads = tr.phases("rev_lead:")
    for p, ix in tr.phases("rev_step:").items():
        rev.append(Segment(tr, np.concatenate([leads.get("rev_lead:" + p.split(":", 1)[1], np.array([], int)), ix]), p))
    out["reverse_fit"] = fit_segments(rev, c0, L20)
    fwd_sel = tr.use & (tr.vf > 0.5) & (np.abs(tr.hitch) < gmax)
    rev_sel = tr.use & (tr.vf < -0.3) & np.array([p.startswith("rev_") for p in tr.phase])
    out["rate_regression"] = {"forward": regress_rate(tr, fwd_sel), "reverse": regress_rate(tr, rev_sel)}
    sf, tf = out["steady_fit"] or {}, out["transient_fit"] or {}
    # The transient fit uses every forward frame below the articulation limit and does not depend
    # on how close a turn came to steady; the steady fit and the per-turn angles check it.
    if "L2" in tf:
        model = {"c": tf["c"], "L2": tf["L2"], "source": "transient (forward)"}
    elif "L2" in sf and len(steady) >= 3:
        model = {"c": sf["c"], "L2": sf["L2"], "source": "steady turns"}
    elif "c" in direct and "L2" in direct:
        model = {"c": direct["c"], "L2": direct["L2"], "source": "direct (no-slip points)"}
    else:
        model = {"c": JUNCTION["c"], "L2": JUNCTION["L2"], "source": "LCC values (nothing fitted)"}
    out["model"] = model
    for x in items:
        k = x["kappa"]
        for key, prm in (("model", model), ("junction", JUNCTION)):
            g = tm.steady_hitch(k, prm["c"], prm["L2"]) if k == k else None
            x[f"hitch_{key}_deg"] = round(math.degrees(g), 2) if g is not None else None
    out["steering"] = steer = steering(tr, max(0.5, (np.nanmax(np.abs(tr.eff[tr.use])) if tr.use.any() else 1.0)))
    out["creep"] = creep(tr)
    out["reverse_straight"] = reverse_straight(tr, model)
    out["reverse_steps"] = reverse_steps(tr, model, L1fit)
    out["config"] = {"truck_rear_z": tr.rear_z(0) if tr.geometry else None, "truck_front_z": tr.geometry.front if tr.geometry else None,
                     "trailer_kingpin_z": trailer.kingpin_z, "trailer_axles_z": trailer.axles,
                     "trailer_axle_mid_z": trailer.axle_z()}
    cfg = out["config"]
    if cfg["truck_rear_z"] is not None and cp.get("config_fifth_wheel_z") is not None:
        cfg["c"] = round(cp["config_fifth_wheel_z"] - cfg["truck_rear_z"], 4)
    if trailer.kingpin_z is not None and trailer.axles:
        cfg["L2_all_axles"] = round(trailer.axle_z() - trailer.kingpin_z, 4)
        cfg["last_axle_behind_kingpin"] = round(trailer.axles[-1] - trailer.kingpin_z, 4)
        grounded = trailer.axles[1:] if trailer.liftable() else trailer.axles
        cfg["L2_lift_axle_up"] = round(sum(grounded) / len(grounded) - trailer.kingpin_z, 4)
    if tr.geometry:
        cfg["L1"] = round(cfg["truck_rear_z"] - cfg["truck_front_z"], 4)
    out["table_md"] = table(out)
    return out


def fmt(v, spec=".3f"):
    return "-" if v is None else format(v, spec) if isinstance(v, (int, float)) else str(v)


def table(out):
    cp, cfg, model = out["coupling"], out["config"], out["model"]
    L1, st, sf, tf, rf = out["L1_fit"] or {}, out["steering"], out["steady_fit"] or {}, out["transient_fit"] or {}, out["reverse_fit"] or {}
    growth = [x["growth_L_m"] for x in out["reverse_straight"] if x.get("growth_L_m")]
    arts = [x["max_deg"] for x in out["articulation"].values()]
    plant = st.get("plant", {})
    plant_text = "; ".join(f"{k} a {v['a']:.3f} c {v['c']:.3f} d {v['delay_frames']}" for k, v in plant.items()) or "-"
    creep = out["creep"]
    rows = [
        ("L1 effective wheelbase at delta 0 (m)", fmt(L1.get("L1_0")), REFERENCE["L1"][0], REFERENCE["L1_junction"][0], fmt(cfg.get("L1"))),
        ("L1 change k in L1_0 + k*delta^2 (m/rad^2); range over turns", f"{fmt(L1.get('k_per_rad2'))}; {L1.get('range', '-')}",
         "shorter at low speed / large angle (tag down)", "not modelled", "-"),
        ("fifth wheel z in truck frame (m)", fmt(cp.get("fifth_wheel_z")), "0.508 behind drive axle (config)", "hitch 0.478 behind ref. (fit)",
         fmt(cp.get("config_fifth_wheel_z"))),
        ("kingpin z in trailer frame (m)", fmt(cp.get("kingpin_z")), "-", "-", fmt(cp.get("config_kingpin_z"))),
        ("c, hitch behind truck no-slip point (m): model / direct / steady / transient",
         f"{fmt(model['c'])} / {fmt(out['direct'].get('c'))} / {fmt(sf.get('c'))} / {fmt(tf.get('c'))}", fmt(REFERENCE["c"][0]),
         fmt(JUNCTION["c"]), fmt(cfg.get("c"))),
        ("fifth wheel behind the configured rear reference (drive axle, tag up) (m)",
         fmt(out["direct"].get("c_from_rear_reference")), "0.478 (LCC fit, hitch behind drive axle)", fmt(JUNCTION["c"]), fmt(cfg.get("c"))),
        ("L2, kingpin to trailer no-slip point (m): model / direct / steady / transient",
         f"{fmt(model['L2'])} / {fmt(out['direct'].get('L2'))} / {fmt(sf.get('L2'))} / {fmt(tf.get('L2'))}",
         "7.851 (LCC), ~8.0 (docs/29)", fmt(JUNCTION["L2"]), f"{fmt(cfg.get('L2_all_axles'))} (3 axles), {fmt(cfg.get('L2_lift_axle_up'))} (lift up)"),
        ("reversing: L2 fitted / hitch growth length (m)", f"{fmt(rf.get('L2'))} / {fmt(float(np.median(growth)) if growth else None)}",
         "- (not measured)", "same model as forward", "-"),
        ("largest articulation (deg)", fmt(max(arts) if arts else None, ".1f"), "-", "up to 73 in its runs (no limit)", "-"),
        ("applied steering limit", f"{fmt(st.get('max_abs_eff'))} (full command: "
         + ", ".join(f"{x['eff']:+.3f} at {x['kmh']:.0f} km/h" for x in st.get("full_command", [])[:4]) + ")",
         "-", fmt(REFERENCE["steer_limit"][0]), "-"),
        ("wheel angle per applied unit (rad): wheels' mean / bicycle angle",
         f"{fmt(st.get('wheel_per_eff'), '.4f')} / {fmt(st.get('delta_per_eff'), '.4f')} (above 0.6: "
         f"{fmt(st.get('wheel_per_eff_above_0.6'), '.4f')} / {fmt(st.get('delta_per_eff_above_0.6'), '.4f')})",
         fmt(REFERENCE["wheel_per_eff"][0], ".4f"), "0.70", "-"),
        ("steering plant per band", plant_text, REFERENCE["plant"][0], "same table, interpolated", "-"),
        ("delay after a command reversal (frames)", fmt(st.get("reversal_delay_frames"), ".1f"), "-", fmt(REFERENCE["delay_frames"][0], "d"), "-"),
        ("fastest applied-steering rate (1/s)", fmt(st.get("max_rate_eff_per_s")), "0.650 at standstill (a, u=1)", "plant", "-"),
        ("creep D / R (km/h)", f"{fmt((creep.get('creep:D') or {}).get('plateau_kmh'), '.2f')} / "
         f"{fmt((creep.get('creep:R') or {}).get('plateau_kmh'), '.2f')}", "-", "-", "-"),
    ]
    head = "| quantity | this run | docs/29, LCC | research/junction_turn | SDK configuration |\n|---|---|---|---|---|\n"
    body = "\n".join("| " + " | ".join(str(c) for c in row) + " |" for row in rows)
    turns_head = ("\n\n| turn | km/h | applied | wheel rad | R_P m | hitch settled deg | hitch at end deg | model deg | "
                  "junction model deg | L1 m | end |\n|---|---|---|---|---|---|---|---|---|---|---|\n")

    def end(x):
        return "steady" if x["steady"] else "at limit" if x["at_limit"] else x["reason"] or "not settled"
    turns_body = "\n".join(f"| {x['phase']} | {x['kmh']:.1f} | {x['eff']:+.3f} | {x['delta']:+.4f} | {fmt(x['R_P'], '.2f')} | "
                           f"{fmt(x['hitch_settled_deg'], '+.2f')} | {x['hitch_end_deg']:+.2f} | {fmt(x['hitch_model_deg'], '+.2f')} | "
                           f"{fmt(x['hitch_junction_deg'], '+.2f')} | {fmt(x['L1'], '.3f')} | {end(x)} |" for x in out["turns"])
    return head + body + (turns_head + turns_body if out["turns"] else "")


def report(out):
    p = lambda *a: print(*a, flush=True)  # noqa: E731
    p(f"frames used: {out['frames']}")
    p("\n== coupling (least-squares common point)")
    p("  " + json.dumps(out["coupling"]))
    p("\n== largest articulation")
    for k, v in out["articulation"].items():
        p(f"  {k}: {json.dumps(v)}")
    p("\n== steady turns")
    for x in out["turns"]:
        p(f"  {x['phase']:16s} v={x['kmh']:5.2f} km/h eff={x['eff']:+.3f} delta={x['delta']:+.4f} R_P={fmt(x['R_P'], '7.2f')} "
          f"hitch settled={fmt(x['hitch_settled_deg'], '+7.2f')} end={x['hitch_end_deg']:+7.2f} (model "
          f"{fmt(x['hitch_model_deg'], '+.2f')}, junction {fmt(x['hitch_junction_deg'], '+.2f')}) L1={fmt(x['L1'])} "
          f"z_P={fmt(x['z_P'])} z_T={fmt(x['z_T'])} {'steady' if x['steady'] else 'at limit' if x['at_limit'] else x['reason']}")
    p("\n== truck L1(delta)  " + json.dumps(out["L1_fit"]))
    p("== trailer direct   " + json.dumps(out["direct"]))
    p("== trailer steady   " + json.dumps(out["steady_fit"]))
    p("== trailer transient (forward) " + json.dumps(out["transient_fit"]))
    p("== trailer transient (reverse) " + json.dumps(out["reverse_fit"]))
    p("== hitch-rate regression " + json.dumps(out["rate_regression"]))
    p("== model used for predictions " + json.dumps(out["model"]))
    p("\n== steering")
    for k, v in out["steering"].items():
        p(f"  {k}: {json.dumps(v)}")
    p("\n== creep")
    for k, v in out["creep"].items():
        p(f"  {k}: {json.dumps(v)}")
    p("\n== reversing straight")
    for x in out["reverse_straight"]:
        p("  " + json.dumps(x))
    p("\n== reversing steering steps")
    for x in out["reverse_steps"]:
        p("  " + json.dumps(x))
    p("\n== configuration  " + json.dumps(out["config"]))
    p("\n" + out["table_md"])


def main():
    run = Path(sys.argv[1])
    rows = [json.loads(line) for line in (run / "frames.jsonl").open()]
    read = lambda name: json.loads((run / name).read_text()) if (run / name).exists() else None  # noqa: E731
    out = analyze(rows, read("truck_config.json"), read("configs.json"), read("results.json"))
    report(out)
    (run / "turn_summary.json").write_text(json.dumps(out, indent=1))
    print("wrote", run / "turn_summary.json", flush=True)


if __name__ == "__main__":
    main()
