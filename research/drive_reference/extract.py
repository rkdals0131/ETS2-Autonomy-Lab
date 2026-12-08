"""Read each drive recording once into a compact cache (cache/<recording>.npz + .json).

    apps/learn/.venv-cuda/Scripts/python research/drive_reference/extract.py [--jobs 6] [--force]

Per recording:
- frames: one row per decoded traffic message, at most every --dt seconds (log time), with the
  truck's latest pose, vehicle state, drive state, assist state, trailer and speed limit.
- traffic: one row per actor per frame (flat arrays, frame index in `f`).
- barriers: every state change of every barrier (all semaphore messages are decoded).
- scene lines (json): the provider's lane boundaries near the truck as segments ("lane": between
  lanes of one direction, "centre": between the directions, "edge": road edges) and its junction
  curves, deduplicated over the recording.
"""
import argparse
import json
import math
import multiprocessing
import pathlib
import sys

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ROOT = pathlib.Path(__file__).resolve().parents[2]
RECORDINGS = ROOT / "bridge" / "recordings"
CACHE = pathlib.Path(__file__).resolve().parent / "cache"

TRAFFIC = "/ets2/ground_truth/traffic"
SEMAPHORES = "/ets2/ground_truth/semaphores"
POSE = "/ets2/ground_truth/ego/pose"
VEHICLE = "/ets2/vehicle/state"
DRIVE = "/ets2/drive/state"
ASSIST = "/ets2/drive/assist"
TRAILERS = "/ets2/vehicle/trailers"
POWERTRAIN = "/ets2/vehicle/powertrain"
CONFIG = "/ets2/vehicle/configuration"
SCENE = "/ets2/map/scene"
TOPICS = [TRAFFIC, SEMAPHORES, POSE, VEHICLE, DRIVE, ASSIST, TRAILERS, POWERTRAIN, CONFIG, SCENE]

FRAME_FIELDS = [
    "t", "x", "y", "z", "yaw", "speed", "yaw_rate", "ax", "steering_in", "throttle_in", "brake_in",
    "armed", "active", "steer_manual", "throttle_manual", "brake_manual",
    "trailer", "trailer_x", "trailer_y", "trailer_yaw", "limit",
    "assist_age", "lcc_state", "acc_active", "lane_change_active", "lane_change_request", "target_speed",
    "set_speed", "curve_lat", "lane_curvature", "driver_throttle", "truck_front", "truck_rear", "acc_mode",
    "lead_valid", "lead_gap",
]
TRAFFIC_FIELDS = ["f", "id", "x", "y", "z", "yaw", "speed", "length", "width", "accel", "towed_by", "kind",
                  "seg_kind", "seg_uid", "blinker"]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def u8(values):
    if isinstance(values, (bytes, bytearray)):
        return np.frombuffer(values, np.uint8)
    return np.asarray(values, np.uint8)


def recordings():
    return sorted(p for p in RECORDINGS.glob("2026120*-*") if (p / "bag").is_dir())


def extract(rec: pathlib.Path, dt: float, force: bool):
    out = CACHE / f"{rec.name}.npz"
    if out.exists() and not force:
        return f"{rec.name}: cached"
    bag = sorted((rec / "bag").glob("*.mcap"))[0]
    factory = DecoderFactory()
    decoders = {}
    st = {k: math.nan for k in FRAME_FIELDS}
    st.update(armed=0, active=0, trailer=0, assist_t=-1e18)
    frames, traffic = [], {k: [] for k in TRAFFIC_FIELDS}
    kinds = {}
    barrier_last, barrier_rows, barrier_where = {}, [], {}
    boundary, junction_lines = {}, {}
    trailer_wheels = []
    last_frame_t = -1e18
    with open(bag, "rb") as fh:
        reader = make_reader(fh)
        for schema, channel, message in reader.iter_messages(topics=TOPICS):
            topic = channel.topic
            t = message.log_time / 1e9
            if topic == TRAFFIC and t - last_frame_t < dt:
                continue
            if topic not in decoders:
                decoders[topic] = factory.decoder_for(channel.message_encoding, schema)
            m = decoders[topic](message.data)
            if topic == POSE:
                p = m.pose
                st.update(x=p.position.x, y=p.position.y, z=p.position.z, yaw=yaw_of(p.orientation))
            elif topic == VEHICLE:
                st.update(speed=m.speed_mps, yaw_rate=m.angular_velocity_base_radps[2], ax=m.acceleration_base_mps2[0],
                          steering_in=m.steering, throttle_in=m.throttle, brake_in=m.brake)
            elif topic == DRIVE:
                st.update(armed=int(m.armed), active=int(m.active), steer_manual=m.steering_manual,
                          throttle_manual=m.throttle_manual, brake_manual=m.brake_manual)
            elif topic == ASSIST:
                st.update(assist_t=t, lcc_state=m.lcc_state, acc_active=int(m.acc_active),
                          lane_change_active=m.lane_change_active, lane_change_request=m.lane_change_request,
                          target_speed=m.target_speed_mps, set_speed=m.set_speed_mps,
                          curve_lat=m.curve_lateral_acceleration_mps2, lane_curvature=m.lane_curvature,
                          driver_throttle=int(m.driver_throttle), truck_front=m.truck_front_m, truck_rear=m.truck_rear_m,
                          acc_mode=m.acc_mode, lead_valid=int(m.lead_valid), lead_gap=m.lead_gap_m)
            elif topic == TRAILERS:
                connected = [tr for tr in m.trailers if tr.connected_available and tr.connected]
                st["trailer"] = int(bool(connected))
                if connected and connected[0].pose_available:
                    tr = connected[0]
                    st.update(trailer_x=tr.position_m[0], trailer_y=tr.position_m[1], trailer_yaw=tr.yaw_rad)
                else:
                    st.update(trailer_x=math.nan, trailer_y=math.nan, trailer_yaw=math.nan)
            elif topic == POWERTRAIN:
                st["limit"] = m.speed_limit_mps if m.speed_limit_mps > 0 else math.nan
            elif topic == CONFIG:
                for tr in m.trailers:
                    if len(tr.wheel_x_m):
                        trailer_wheels.append([float(min(tr.wheel_x_m)), float(max(tr.wheel_x_m)),
                                               float(tr.hook_position_m[0])])
            elif topic == SCENE:
                d = json.loads(m.data)
                content = d.get("content") or {}
                for line in content.get("lines", []):
                    pts = line.get("points") or []
                    if len(pts) < 2:
                        continue
                    if line["kind"] in ("lane", "centre", "edge"):
                        for p0, p1 in zip(pts, pts[1:]):
                            key = (line["kind"], round((p0[0] + p1[0]) / 2), round((p0[1] + p1[1]) / 2))
                            boundary.setdefault(key, [p0[0], p0[1], p1[0], p1[1]])
                    elif line["kind"] == "junction":
                        key = (line.get("prefab"), line.get("curve"))
                        junction_lines.setdefault(key, [p[:2] for p in pts])
            elif topic == SEMAPHORES:
                kind = u8(m.kind)
                for k in range(len(kind)):
                    if kind[k] != 2:
                        continue
                    key = (int(m.prefab_uid[k]), int(m.number[k]), round(m.x[k], 1), round(m.y[k], 1))
                    s = int(m.state[k])
                    if barrier_last.get(key) != s:
                        barrier_rows.append((t, len(barrier_where) if key not in barrier_where else barrier_where[key][0], s))
                        if key not in barrier_where:
                            barrier_where[key] = (len(barrier_where), m.x[k], m.y[k], getattr(m, 'z', ())[k], m.yaw[k])
                        barrier_last[key] = s
            elif topic == TRAFFIC:
                if not m.available or not math.isfinite(st["x"]):
                    continue
                last_frame_t = t
                fi = len(frames)
                row = dict(st)
                row["t"] = t
                row["assist_age"] = t - st["assist_t"]
                frames.append([row[k] for k in FRAME_FIELDS])
                n = len(m.id)
                seg_kind = np.zeros(n, np.int8)
                seg_uid = np.zeros(n, np.uint64)
                if len(getattr(m, 'path_first', ())) == n and len(getattr(m, 'path_kind', ())):
                    pf, pc = np.asarray(getattr(m, 'path_first', ()), np.int64), u8(getattr(m, 'path_count', ()))
                    pk, pu = u8(getattr(m, 'path_kind', ())), np.asarray(getattr(m, 'path_item_uid', ()), dtype=np.uint64)
                    has = pc > 0
                    seg_kind[has] = pk[pf[has]]
                    seg_uid[has] = pu[pf[has]]
                blink = u8(getattr(m, 'blinker_state', ())) if len(getattr(m, 'blinker_state', ())) == n else np.full(n, 255, np.uint8)
                kind_codes = []
                for kname in (m.kind if len(getattr(m, 'kind', ())) == n else [""] * n):
                    if kname not in kinds:
                        kinds[kname] = len(kinds)
                    kind_codes.append(kinds[kname])
                accel = np.asarray(getattr(m, 'accel_mps2', ())) if len(getattr(m, 'accel_mps2', ())) == n else np.full(n, np.nan)
                z = np.asarray(getattr(m, 'z', ())) if len(getattr(m, 'z', ())) == n else np.full(n, np.nan)
                towed = np.asarray(getattr(m, 'towed_by', ()), np.uint64) if len(getattr(m, 'towed_by', ())) == n else np.zeros(n, np.uint64)
                cols = dict(f=np.full(n, fi, np.int32), id=np.asarray(m.id, np.uint64), x=np.asarray(m.x), y=np.asarray(m.y),
                            z=z, yaw=np.asarray(m.yaw), speed=np.asarray(m.speed_mps), length=np.asarray(m.length_m),
                            width=np.asarray(m.width_m), accel=accel, towed_by=towed, kind=np.asarray(kind_codes, np.int16),
                            seg_kind=seg_kind, seg_uid=seg_uid, blinker=blink)
                for k in TRAFFIC_FIELDS:
                    traffic[k].append(cols[k])
    arrays = {"frames": np.asarray(frames, float)}
    for k in TRAFFIC_FIELDS:
        arrays["tr_" + k] = np.concatenate(traffic[k]) if traffic[k] else np.zeros(0)
    arrays["barrier_changes"] = np.asarray(barrier_rows, float).reshape(-1, 3)
    where = sorted(barrier_where.items(), key=lambda kv: kv[1][0])
    arrays["barrier_where"] = np.asarray([[v[1], v[2], v[3], v[4]] for _, v in where], float).reshape(-1, 4)
    arrays["barrier_uid"] = np.asarray([k[0] for k, _ in where], np.uint64)
    arrays["barrier_number"] = np.asarray([k[1] for k, _ in where], np.int64)
    CACHE.mkdir(exist_ok=True)
    np.savez_compressed(out, **arrays)
    meta = {"recording": rec.name, "frame_fields": FRAME_FIELDS, "kinds": sorted(kinds, key=kinds.get),
            "boundaries": {kind: [v for k, v in boundary.items() if k[0] == kind] for kind in ("lane", "centre", "edge")},
            "junction_lines": [{"prefab": k[0], "curve": k[1], "points": v} for k, v in junction_lines.items()],
            "trailer_wheels": trailer_wheels[-1] if trailer_wheels else None}
    (CACHE / f"{rec.name}.json").write_text(json.dumps(meta))
    return f"{rec.name}: {len(frames)} frames, {len(arrays['tr_id'])} actor rows, {len(barrier_rows)} barrier changes, " \
           f"{len(boundary)} boundary segments, {len(junction_lines)} junction curves, kinds {sorted(kinds)}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dt", type=float, default=0.05)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("names", nargs="*")
    a = ap.parse_args()
    recs = [r for r in recordings() if not a.names or r.name in a.names]
    with multiprocessing.Pool(min(a.jobs, 6, len(recs))) as pool:
        for line in pool.starmap(extract, [(r, a.dt, a.force) for r in recs]):
            print(line, flush=True)


if __name__ == "__main__":
    sys.exit(main())
