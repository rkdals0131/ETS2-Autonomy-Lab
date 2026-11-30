"""Traffic statistics from a drive recording (MCAP, ROS 2 CDR), read without ROS: the message
definitions stored in the file decode it (mcap, mcap-ros2-support).

    python bag_traffic.py ../../bridge/recordings/20261201-010731-6e11b4e7/bag --out data/traffic_20261201.json

Inputs: /ets2/ground_truth/traffic (TrafficState: boxes, speed, acceleration, kind, model,
towed_by), /ets2/ground_truth/ego/pose (the truck's position), /ets2/vehicle/powertrain
(speed_limit_mps: the dashboard's limit of the truck's road), /ets2/drive/assist (set speed,
lead gap). Traffic is sampled every --dt seconds (default 0.2 s).

Vehicle classes (from TrafficState.kind, model and length): car (kind "" and box < 5.3 m), van
(kind "" and 5.3-8 m), bus_or_long (kind "" and >= 8 m), truck (kind contains "truck": the
tractor's box), trailer (kind "trailer", by what tows it: truck_trailer, car_trailer), train
(kind starts with "train", left out of everything but the counts).

What it computes, and how:
- speed / limit: for moving vehicles (> 1 m/s) within --near-m of the truck, heading within 20
  degrees of the truck's (same direction, so very likely the same road and limit), divided by the
  truck's current limit (samples with no limit are left out).
- acceleration: TrafficState.accel_mps2 (the actor's physics) where finite, per class: positive
  values (accelerating) and negative values (braking) percentiles, moving vehicles only.
- box lengths: one value per id (its median), per class.
- following: without lane geometry, a vehicle follows another when the other's box centre is
  ahead of it in its own frame (heading within 10 degrees of each other), laterally within 1.2 m
  of its own centre line (less than half a 3.5-4.5 m lane, so a vehicle in the next lane is not
  taken), and the bumper gap is under 100 m; the nearest such box is the leader. Time headway =
  bumper gap (centre distance along the follower's heading minus half of both lengths) / the
  follower's speed, for followers above 5 m/s that are not trailers. Curves bend this rule: on a
  tight curve a leader 60 m ahead is laterally off the follower's line and is missed.
- density: vehicles (trailers and trains left out) within 200 m of the truck per sample, all and
  moving only.
"""
import argparse
import collections
import json
import math
import pathlib

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

TRAFFIC = "/ets2/ground_truth/traffic"
POSE = "/ets2/ground_truth/ego/pose"
POWERTRAIN = "/ets2/vehicle/powertrain"
ASSIST = "/ets2/drive/assist"
VEHICLE = "/ets2/vehicle/state"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def classify(kind, length, root_kind):
    if kind.startswith("train") or root_kind.startswith("train"):
        return "train"
    if kind == "trailer":
        return "truck_trailer" if "truck" in root_kind else "car_trailer"
    if "truck" in kind:
        return "truck"
    if length < 5.3:
        return "car"
    if length < 8:
        return "van"
    return "bus_or_long"


def percentiles(values, ps=(5, 25, 50, 75, 95)):
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    if not len(v):
        return {"n": 0}
    out = {"n": int(len(v)), "mean": round(float(v.mean()), 3)}
    out.update({f"p{p}": round(float(np.percentile(v, p)), 3) for p in ps})
    return out


def analyse(path, dt=0.2, near_m=200.0):
    path = pathlib.Path(path)
    if path.is_dir():
        path = sorted(path.glob("*.mcap"))[0]
    ego = None          # (x, y, yaw)
    limit = math.nan
    set_speeds, lead_gaps, limits_seen, ego_speeds = [], [], [], []
    last_sample = -1e9
    t_first = t_last = None
    speed_ratio = collections.defaultdict(list)
    ratio_by_limit = collections.defaultdict(lambda: collections.defaultdict(list))
    speeds_kmh = collections.defaultdict(list)
    acc_pos = collections.defaultdict(list)
    acc_neg = collections.defaultdict(list)
    lengths = collections.defaultdict(lambda: collections.defaultdict(list))
    headways = collections.defaultdict(list)
    gaps = collections.defaultdict(list)
    count_all, count_moving, share_truck, share_trailer_samples = [], [], [], []
    ids_by_class = collections.defaultdict(set)
    stopped = collections.Counter()
    samples = 0
    with open(path, "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, channel, message, m in reader.iter_decoded_messages(topics=[TRAFFIC, POSE, POWERTRAIN, ASSIST, VEHICLE]):
            t = message.log_time / 1e9
            topic = channel.topic
            if topic == POSE:
                p = m.pose
                ego = (p.position.x, p.position.y, yaw_of(p.orientation))
                continue
            if topic == POWERTRAIN:
                limit = m.speed_limit_mps if m.speed_limit_mps > 0 else math.nan
                continue
            if topic == VEHICLE:
                if t - (ego_speeds[-1][0] if ego_speeds else -1e9) >= dt:
                    ego_speeds.append((t, m.speed_mps))
                continue
            if topic == ASSIST:
                if m.acc_active and (not set_speeds or t - set_speeds[-1][0] >= dt):
                    set_speeds.append((t, m.set_speed_mps))
                    if m.lead_valid:
                        lead_gaps.append(m.lead_gap_m)
                continue
            # Traffic.
            if ego is None or not m.available or t - last_sample < dt:
                continue
            last_sample = t
            t_first = t if t_first is None else t_first
            t_last = t
            samples += 1
            limits_seen.append(limit)
            n = len(m.id)
            ids = list(m.id)
            index = {i: k for k, i in enumerate(ids)}
            kinds, models, towed = list(m.kind), list(m.model), list(m.towed_by)
            x, y, yaw = np.asarray(m.x), np.asarray(m.y), np.asarray(m.yaw)
            v, length = np.asarray(m.speed_mps), np.asarray(m.length_m)
            acc = np.asarray(m.accel_mps2) if len(m.accel_mps2) == n else np.full(n, np.nan)

            def root(k):
                seen = 0
                while towed[k] and towed[k] in index and seen < 8:
                    k = index[towed[k]]
                    seen += 1
                return k

            cls = []
            for k in range(n):
                r = root(k)
                cls.append(classify(kinds[k], length[k], kinds[r]))
            dist = np.hypot(x - ego[0], y - ego[1])
            same_dir = np.array([abs(angle_diff(yaw[k], ego[2])) < math.radians(20) for k in range(n)])
            near = dist <= near_m
            vehicles = [k for k in range(n) if near[k] and cls[k] not in ("train",) and not cls[k].endswith("trailer")]
            moving = [k for k in vehicles if v[k] > 1.0]
            count_all.append(len(vehicles))
            count_moving.append(len(moving))
            if vehicles:
                share_truck.append(sum(cls[k] == "truck" for k in vehicles) / len(vehicles))
                share_trailer_samples.append(sum(cls[k].endswith("trailer") for k in range(n) if near[k]) / max(1, sum(1 for k in range(n) if near[k] and cls[k] != "train")))
            for k in range(n):
                c = cls[k]
                if c == "train":
                    continue
                ids_by_class[c].add(ids[k])
                lengths[c][ids[k]].append(float(length[k]))
                if not near[k]:
                    continue
                if v[k] <= 1.0:
                    if not c.endswith("trailer"):
                        stopped[c] += 1
                    continue
                if c.endswith("trailer"):
                    continue
                speeds_kmh[c].append(v[k] * 3.6)
                if same_dir[k] and math.isfinite(limit):
                    speed_ratio[c].append(v[k] / limit)
                    ratio_by_limit[c][str(int(round(limit * 3.6)))].append(v[k] / limit)
                if math.isfinite(acc[k]):
                    (acc_pos if acc[k] >= 0 else acc_neg)[c].append(float(acc[k]))
            # Following pairs among boxes near the truck.
            near_idx = [k for k in range(n) if near[k] and cls[k] != "train"]
            for k in near_idx:
                if cls[k].endswith("trailer") or v[k] <= 5.0:
                    continue
                c, s = math.cos(yaw[k]), math.sin(yaw[k])
                best = None
                for j in near_idx:
                    if j == k or abs(angle_diff(yaw[j], yaw[k])) > math.radians(10):
                        continue
                    dx, dy = x[j] - x[k], y[j] - y[k]
                    along, across = dx * c + dy * s, -dx * s + dy * c
                    if along <= 0 or abs(across) > 1.2:
                        continue
                    gap = along - (length[j] + length[k]) / 2
                    if gap < 0 or gap > 100:
                        continue
                    if best is None or gap < best:
                        best = gap
                if best is not None:
                    headways[cls[k]].append(best / v[k])
                    gaps[cls[k]].append(best)
    duration = (t_last - t_first) if t_first is not None else 0.0
    lim = np.asarray(limits_seen, dtype=float)
    lim_kmh = np.round(lim[np.isfinite(lim)] * 3.6)
    limit_hist = {str(int(k)): round(float(c) / max(1, len(lim)), 3) for k, c in zip(*np.unique(lim_kmh, return_counts=True))}
    ego_v = np.array([s for _, s in ego_speeds]) * 3.6
    summary = {
        "recording": str(path.parent.name if path.parent.name != "bag" else path.parent.parent.name),
        "duration_s": round(duration, 1),
        "traffic_samples": samples,
        "sample_dt_s": dt,
        "near_m": near_m,
        "truck_limit_kmh_share": limit_hist,
        "truck_limit_unknown_share": round(float(np.mean(~np.isfinite(lim))) if len(lim) else 1.0, 3),
        "truck_speed_kmh": percentiles(ego_v),
        "set_speed_kmh": percentiles(np.array([s for _, s in set_speeds]) * 3.6),
        "truck_lead_gap_m": percentiles(lead_gaps),
        "vehicles_within_200m": {"all": percentiles(count_all), "moving": percentiles(count_moving)},
        "truck_share_of_vehicles_within_200m": percentiles(share_truck),
        "trailer_share_of_boxes_within_200m": percentiles(share_trailer_samples),
        "distinct_ids": {c: len(s) for c, s in sorted(ids_by_class.items())},
        "stopped_samples_within_200m": dict(stopped),
        "classes": {},
    }
    for c in sorted(set(speeds_kmh) | set(lengths)):
        per_id = [float(np.median(v)) for v in lengths[c].values()]
        summary["classes"][c] = {
            "length_m": percentiles(per_id),
            "speed_kmh": percentiles(speeds_kmh.get(c, [])),
            "speed_over_limit_same_direction": percentiles(speed_ratio.get(c, [])),
            "speed_over_limit_by_limit_kmh": {k: percentiles(v) for k, v in sorted(ratio_by_limit[c].items())},
            "accel_mps2": percentiles(acc_pos.get(c, [])),
            "decel_mps2": percentiles(acc_neg.get(c, [])),
            "time_headway_s": percentiles(headways.get(c, [])),
            "following_gap_m": percentiles(gaps.get(c, [])),
        }
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", help="the recording's bag folder or .mcap file")
    ap.add_argument("--out", default="data/traffic_stats.json")
    ap.add_argument("--dt", type=float, default=0.2)
    ap.add_argument("--near-m", type=float, default=200.0)
    args = ap.parse_args()
    summary = analyse(args.bag, args.dt, args.near_m)
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    print("wrote", out)


if __name__ == "__main__":
    main()
