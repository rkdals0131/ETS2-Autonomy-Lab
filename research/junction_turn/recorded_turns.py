"""Drive the two kinematic models with the recorded tractor path and compare to the game's trailer (docs/36).

    python recorded_turns.py <out dir> <bag dir>...   (apps/learn/.venv-cuda: mcap, mcap_ros2)


Per bag: GT base_link pose, GT trailer origin pose (kingpin = origin + hook along the trailer yaw),
applied steering, yaw rate and speed. Models (c = fifth wheel behind base_link, L2 = kingpin to the
trailer's no-slip point, the tractrix junction_geometry::detail::roll uses):
  research_s24: c 0.478, L2 7.851, delta = 0.70 applied, L1 3.158
  measured:     c 0.513, L2 7.937, delta = 0.698 applied, L1 3.126 + 0.276 delta^2
Output: one JSON per bag with per-turn metrics and steering-curvature residuals.
"""
import json
import math
import pathlib
import sys

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

POSE, TRAILER, CONFIG = "/ets2/ground_truth/ego/pose", "/ets2/ground_truth/trailer/pose", "/ets2/vehicle/configuration"
ACT, STATE, STATUS = "/ets2/vehicle/actuation", "/ets2/vehicle/state", "/ets2/vehicle/status"
MODELS = {
    "research_s24": dict(c=0.478, L2=7.851, per_unit=0.70, L1=lambda d: 3.158 + 0 * d),
    "measured": dict(c=0.513, L2=7.937, per_unit=0.698, L1=lambda d: 3.126 + 0.276 * d * d),
}
REAR_BEHIND_ORIGIN = 7.045   # the game's parking check point behind the trailer origin (research/job_target)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load(bag_dir):
    ego, trl, act, st, status = [], [], [], [], []
    cfg = {}
    for f in sorted(pathlib.Path(bag_dir).glob("*.mcap")):
        with open(f, "rb") as fh:
            reader = make_reader(fh, decoder_factories=[DecoderFactory()])
            for _, ch, msg, m in reader.iter_decoded_messages(topics=[POSE, TRAILER, CONFIG, ACT, STATE, STATUS]):
                t = msg.log_time / 1e9
                if ch.topic == CONFIG:
                    cfg["truck_id"] = m.truck_id
                    cfg["hook_base"] = list(m.hook_base_m)
                    for tr in m.trailers:
                        if tr.index == 0:
                            cfg["trailer_id"] = tr.id
                            cfg["body_type"] = tr.body_type
                            cfg["accessory"] = tr.cargo_accessory_id
                            if tr.hook_available:
                                cfg["hook"] = float(tr.hook_position_m[0])
                            cfg["trailer_wheel_x"] = [float(x) for x in tr.wheel_x_m]
                    continue
                if ch.topic == ACT:
                    act.append((t, m.steering_applied))
                elif ch.topic == STATE:
                    st.append((t, m.speed_mps, m.angular_velocity_base_radps[2]))
                elif ch.topic == STATUS:
                    status.append((t, m.lift_axle_indicator, m.trailer_lift_axle_raised))
                else:
                    p = m.pose
                    (ego if ch.topic == POSE else trl).append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
    return np.array(ego), np.array(trl), np.array(act), np.array(st), np.array(status, dtype=float), cfg


def nearest(src_t, dst_t, tol=0.02):
    i = np.clip(np.searchsorted(src_t, dst_t), 1, len(src_t) - 1)
    i = np.where(np.abs(src_t[i - 1] - dst_t) < np.abs(src_t[i] - dst_t), i - 1, i)
    return i, np.abs(src_t[i] - dst_t) < tol


def integrate(base, psi, theta0, c, L2, sub=4):
    """Trailer yaw along the recorded base_link path: the no-slip point L2 behind the kingpin trails it."""
    k = base - c * np.stack([np.cos(psi), np.sin(psi)], 1)
    th = np.empty(len(base))
    th[0] = theta0
    for j in range(1, len(base)):
        t = th[j - 1]
        for _ in range(sub):
            d = (k[j] - k[j - 1]) / sub
            t = t + (-math.sin(t) * d[0] + math.cos(t) * d[1]) / L2
        th[j] = t
    return th, k


def path_distance(points, path):
    """Smallest distance from each point to the polyline (dense enough to use vertices)."""
    out = np.empty(len(points))
    for i in range(0, len(points)):
        d = np.hypot(path[:, 0] - points[i, 0], path[:, 1] - points[i, 1])
        out[i] = d.min()
    return out


def run(bag_dir):
    ego, trl, act, st, status, cfg = load(bag_dir)
    name = pathlib.Path(bag_dir).parent.name
    res = {"bag": name, "cfg": cfg, "turns": [], "steer": {}}
    if len(ego) < 100 or len(trl) < 100:
        res["note"] = "no ego or trailer pose"
        return res
    hook = cfg.get("hook", 5.0658)
    it, ok = nearest(trl[:, 0], ego[:, 0])
    e = ego[ok]
    tr = trl[it[ok]]
    if len(status):
        res["lift_tractor_indicator_share"] = float(status[:, 1].mean())
        res["trailer_lift_raised_share"] = float(status[:, 2].mean())
    base = e[:, 1:3]
    psi = e[:, 3]
    th_rec = tr[:, 3]
    beta_rec = wrap(psi - th_rec)
    kp_rec = tr[:, 1:3] + hook * np.stack([np.cos(th_rec), np.sin(th_rec)], 1)
    rear_rec = tr[:, 1:3] - REAR_BEHIND_ORIGIN * np.stack([np.cos(th_rec), np.sin(th_rec)], 1)
    # forward motion of base_link along its heading
    ds = np.r_[0, np.hypot(np.diff(base[:, 0]), np.diff(base[:, 1]))]
    fwd = np.r_[0, np.diff(base[:, 0]) * np.cos(psi[1:]) + np.diff(base[:, 1]) * np.sin(psi[1:])]
    dt = np.r_[1, np.diff(e[:, 0])]
    # kingpin seen by the game, along base_link x (S86: about -0.50)
    along = (kp_rec[:, 0] - base[:, 0]) * np.cos(psi) + (kp_rec[:, 1] - base[:, 1]) * np.sin(psi)
    res["gt_kingpin_along_median"] = float(np.median(along))
    # segments of continuous forward motion (no reverse step, no time gap, no teleport)
    good = (fwd > -1e-3) & (dt < 0.1) & (ds < 2.0)
    seg_id = np.cumsum(~good)
    turns = []
    for sid in np.unique(seg_id):
        idx = np.nonzero(seg_id == sid)[0]
        if len(idx) < 300:
            continue
        b, p, th0 = base[idx], psi[idx], th_rec[idx]
        travel = np.cumsum(ds[idx])
        if travel[-1] < 60:
            continue
        sims = {}
        for mname, mp in MODELS.items():
            th_m, k_m = integrate(b, p, th0[0], mp["c"], mp["L2"])
            rear_m = k_m - (hook + REAR_BEHIND_ORIGIN) * np.stack([np.cos(th_m), np.sin(th_m)], 1)
            sims[mname] = (wrap(p - th_m), rear_m)
        br = beta_rec[idx]
        # turns: peaks of |beta| over 15 deg, window from |beta| < 3 deg before to after; skip the first 40 m (start transient)
        absb = np.abs(br)
        i = 0
        n = len(idx)
        while i < n:
            if absb[i] > math.radians(15) and travel[i] > 40:
                a = i
                while a > 0 and absb[a] > math.radians(3):
                    a -= 1
                z = i
                while z < n - 1 and absb[z] > math.radians(3):
                    z += 1
                pk = a + int(np.argmax(absb[a:z + 1]))
                # the tractor path around the turn (for off-track), +-40 m
                lo = np.searchsorted(travel, travel[a] - 40)
                hi = min(n, np.searchsorted(travel, travel[z] + 10))
                path = b[lo:hi]
                win = slice(a, z + 1)
                speeds = ds[idx][win] / np.maximum(dt[idx][win], 1e-3)
                t = {"t0": float(e[idx[a], 0]), "len_m": float(travel[z] - travel[a]), "peak_beta_rec_deg": float(np.degrees(br[pk])),
                     "v_median_kmh": float(np.median(speeds) * 3.6), "yaw_change_deg": float(np.degrees(wrap(p[z] - p[a])))}
                off_rec = path_distance(rear_rec[idx][win][::3], path)
                t["offtrack_rec_m"] = float(off_rec.max())
                for mname, (bm, rm) in sims.items():
                    db = wrap(bm[win] - br[win])
                    t[mname] = {"beta_err_max_deg": float(np.degrees(np.abs(db).max())),
                                "beta_err_rms_deg": float(np.degrees(np.sqrt(np.mean(db ** 2)))),
                                "beta_err_at_peak_deg": float(np.degrees(db[pk - a])),
                                "peak_beta_deg": float(np.degrees(bm[pk])),
                                "rear_err_max_m": float(np.hypot(*(rm[win] - rear_rec[idx][win]).T).max()),
                                "offtrack_m": float(path_distance(rm[win][::3], path).max())}
                turns.append(t)
                i = z + 1
            else:
                i += 1
    res["turns"] = turns
    # steering -> curvature (forward, 1-8 m/s, |kappa| > 0.02 /m)
    if len(act) and len(st):
        ia, oka = nearest(act[:, 0], st[:, 0])
        s = st[oka]
        u = act[ia[oka], 1]
        v, r = s[:, 1], s[:, 2]
        sel = (v > 1) & (v < 8) & (np.abs(r / np.maximum(v, 1e-3)) > 0.02)
        k_rec = r[sel] / v[sel]
        for mname, mp in MODELS.items():
            d = -u[sel] * mp["per_unit"]     # SDK steering: + right; left turn = + yaw rate
            k_m = np.tan(d) / mp["L1"](d)
            if np.median(np.sign(k_m) * np.sign(k_rec)) < 0:
                k_m = -k_m
            err = k_m - k_rec
            res["steer"][mname] = {"n": int(sel.sum()), "median_abs_err": float(np.median(np.abs(err))),
                                   "median_rel_err": float(np.median(err / k_rec)), "rms_err": float(np.sqrt(np.mean(err ** 2)))}
    return res


def summary(out):
    """Box-trailer bags (hook 5.066 m; the first recordings carry no configuration and are listed by name),
    turns whose yaw change and peak hitch agree in sign, split at 20 km/h."""
    rows = []
    for f in sorted(out.glob("*.json")):
        r = json.loads(f.read_text())
        hook = r.get("cfg", {}).get("hook")
        if (hook is not None and abs(hook - 5.066) < 0.01) or (hook is None and r["bag"].startswith("20261201-110804")):
            rows += r["turns"]
    rows = [t for t in rows if np.sign(t["yaw_change_deg"]) == np.sign(t["peak_beta_rec_deg"]) or abs(t["yaw_change_deg"]) < 20]
    for name, sel in (("v < 20 km/h", lambda t: t["v_median_kmh"] < 20), ("v >= 20 km/h", lambda t: t["v_median_kmh"] >= 20)):
        T = [t for t in rows if sel(t)]
        if not T:
            continue
        print(f"{name}: {len(T)} turns, |peak hitch| median {np.median([abs(t['peak_beta_rec_deg']) for t in T]):.1f} deg")
        for m in MODELS:
            rms = np.array([t[m]["beta_err_rms_deg"] for t in T]); mx = np.array([t[m]["beta_err_max_deg"] for t in T])
            rr = np.array([t[m]["rear_err_max_m"] for t in T]); off = np.array([t[m]["offtrack_m"] - t["offtrack_rec_m"] for t in T])
            print(f"  {m:13s} hitch rms median {np.median(rms):.2f} p90 {np.percentile(rms, 90):.2f}, max median {np.median(mx):.2f} deg; "
                  f"rear point max error median {np.median(rr):.3f} m; off-track model - recording median {np.median(off):+.3f} "
                  f"(p10 {np.percentile(off, 10):+.3f}, p90 {np.percentile(off, 90):+.3f}) m")
        print(f"  measured closer (rms) in {sum(t['measured']['beta_err_rms_deg'] < t['research_s24']['beta_err_rms_deg'] for t in T)}/{len(T)}")


if __name__ == "__main__":
    if sys.argv[1] == "--summary":
        summary(pathlib.Path(sys.argv[2]))
        sys.exit(0)
    out = pathlib.Path(sys.argv[1])
    for d in sys.argv[2:]:
        r = run(d)
        (out / (pathlib.Path(d).parent.name + ".json")).write_text(json.dumps(r, indent=1))
        print(r["bag"], len(r["turns"]), "turns")
