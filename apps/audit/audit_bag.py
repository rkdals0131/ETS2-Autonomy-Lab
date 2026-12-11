"""Reads a drive recording (MCAP, ROS 2 CDR) into plain numpy arrays, without ROS: the message
definitions stored in the file decode it (mcap, mcap-ros2-support, in apps/learn/.venv-cuda). The only
module of apps/audit that imports mcap; audit_lib.py works on what this returns.

One pass over the file: every message's log time and size per topic (rates, gaps, sizes), and the
topics the audit needs decoded, the busy ones thinned (traffic every traffic_dt_s, semaphores every
semaphore_dt_s). Times are seconds since the epoch (the bag's log times).

The result is a dict of numpy arrays keyed "group/field" (e.g. "vehicle/speed"); ragged groups
(traffic, semaphores, lane) keep their entries concatenated with "group/off" (n + 1 offsets).
save()/load() keep it as an .npz next to the outputs, so the detectors can run again without the
bag.
"""
import json
import math
from pathlib import Path

import numpy as np

import audit_lib as al

CACHE_VERSION = 8

VEHICLE = "/ets2/vehicle/state"
POSE = "/ets2/ground_truth/ego/pose"
TRAILER = "/ets2/ground_truth/trailer/pose"
ACTUATION = "/ets2/vehicle/actuation"
DRIVE_STATE = "/ets2/drive/state"
POWERTRAIN = "/ets2/vehicle/powertrain"
ASSIST = "/ets2/drive/assist"
BEHAVIOR = "/ets2/planning/behavior"
STOP = "/ets2/planning/stop"
TURN_SIGNAL = "/ets2/planning/turn_signal"
ACTIVATE = "/ets2/planning/activate"
POLICY = "/ets2/planning/policy"
TRAFFIC = "/ets2/ground_truth/traffic"
SEMAPHORES = "/ets2/ground_truth/semaphores"
LANE = "/ets2/drive/lane"
DIAGNOSTICS = "/diagnostics"
IMU = "/ets2/imu/data_raw"
YARD_STATUS = "/ets2/planning/yard_status"
GAME_EVENTS = "/ets2/game/events"
STATUS = "/ets2/vehicle/status"
TRAILERS = "/ets2/vehicle/trailers"
PLANNER_DEBUG = "/ets2/planning/debug"
ROUTE = "/ets2/map/route"
OCCUPANCY = "/ets2/perception/occupancy"
LANE_FILE = "/ets2/map/lane_file/main"
DRIVE_COMMAND = "/ets2/drive/command"

ASSIST_FIELDS = ("lcc_state", "acc_active", "lane_path_id", "lane_s_m", "lane_remaining_m", "lateral_offset_m",
                 "heading_error_rad", "merge_offset_m", "merge_heading_rad", "lane_curvature", "lane_source",
                 "lane_change_request", "lane_change_active", "lane_change_interrupted", "lcc_status",
                 "wheel_angle_target_rad", "steering_target", "steering_input", "steering_applied", "set_speed_mps",
                 "target_speed_mps", "acc_mode", "accel_target_mps2", "lead_valid", "lead_gap_m", "lead_speed_mps",
                 "mass_kg", "grade", "lane_width_m", "driver_throttle", "lead_id", "target_gap_m", "truck_front_m",
                 "truck_rear_m", "turn_signal_by", "turn_signal_cancelled")
WEAR_FIELDS = ("wear_engine", "wear_transmission", "wear_cabin", "wear_chassis", "wear_wheels", "job_cargo_damage")
DRIVE_REASONS = ("", "command", "manual", "paused", "released", "timeout", "disabled", "error", "other")


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class _Group:
    """Rows of one decoded topic: append dicts of scalars, then arrays."""

    def __init__(self):
        self.rows = {}

    def add(self, **values):
        for k, v in values.items():
            self.rows.setdefault(k, []).append(v)

    def arrays(self, prefix, out):
        for k, v in self.rows.items():
            if v and isinstance(v[0], str):
                out[f"{prefix}/{k}"] = np.asarray(v, dtype=str)
            elif v and isinstance(v[0], (bool, np.bool_)):
                out[f"{prefix}/{k}"] = np.asarray(v, dtype=bool)
            elif v and isinstance(v[0], int) and not isinstance(v[0], bool) and abs(max(v, key=abs)) >= 2**53:
                out[f"{prefix}/{k}"] = np.asarray(v, dtype=np.uint64)
            else:
                out[f"{prefix}/{k}"] = np.asarray(v, dtype=float)


class _Ragged:
    """Samples of variable length: per sample a time and a dict of equal-length lists."""

    def __init__(self):
        self.t, self.counts, self.cols = [], [], {}

    def add(self, t, **cols):
        n = None
        for k, v in cols.items():
            v = list(v)
            n = len(v) if n is None else n
            self.cols.setdefault(k, []).extend(v)
        self.t.append(t)
        self.counts.append(n or 0)

    def arrays(self, prefix, out, kinds=()):
        out[f"{prefix}/t"] = np.asarray(self.t, dtype=float)
        out[f"{prefix}/off"] = np.concatenate([[0], np.cumsum(self.counts)]).astype(np.int64)
        for k, v in self.cols.items():
            if k in kinds:
                out[f"{prefix}/{k}"] = np.asarray(v, dtype=str)
            elif k in ("id", "towed_by", "prefab_uid"):
                out[f"{prefix}/{k}"] = np.asarray(v, dtype=np.uint64)
            else:
                out[f"{prefix}/{k}"] = np.asarray(v, dtype=float)


def _diag_values(m):
    """The relay's counters from one /diagnostics message (DiagnosticArray of the ets2_relay status)."""
    out = {}
    for status in m.status:
        if status.name != "ets2_relay":
            continue
        out["level"] = int(status.level)
        out["message"] = status.message
        for kv in status.values:
            try:
                v = json.loads(kv.value)
            except (ValueError, TypeError):
                v = kv.value
            if kv.key == "drive_commands" and isinstance(v, dict):
                for key in ("rejected_commands", "stale_commands", "rejected_signal_presses", "rejected_activate_presses",
                            "rejected_overlay_paths", "forwarded_commands"):
                    out[key] = float(v.get(key, math.nan) or 0)
                age = v.get("command_age") or {}
                out["command_age_max_ms"] = float(age.get("max_ms", math.nan) or math.nan) if isinstance(age, dict) else math.nan
            elif kv.key == "slow_publishes" and isinstance(v, dict):
                out["slow_publishes"] = float(v.get("count", 0))
            elif kv.key in ("queue_dropped", "state_dropped", "mixed_frame_lidars") and isinstance(v, (int, float)):
                out[kv.key] = float(v)
    return out


def read_bag(path, traffic_dt_s=0.1, semaphore_dt_s=0.5, progress=None):
    """The arrays of one recording (bag folder or .mcap file). progress(fraction) is called now and then."""
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    path = Path(path)
    if path.is_dir():
        files = sorted(path.glob("*.mcap"))
        if not files:
            files = sorted((path / "bag").glob("*.mcap"))
        if not files:
            raise FileNotFoundError(f"no .mcap in {path}")
        path = files[0]
    factory = DecoderFactory()
    decoders = {}
    g = {name: _Group() for name in ("vehicle", "pose", "trailer", "actuation", "drive", "powertrain", "assist",
                                     "behavior", "stop", "turn_signal", "activate", "policy", "diag", "imu",
                                     "yard", "game_event", "status", "trailer_wear", "pdebug", "route", "lane_file",
                                     "command")}
    traffic, semaphores, lane = _Ragged(), _Ragged(), _Ragged()
    route_line, obstacle_cells = _Ragged(), _Ragged()
    last_trailer_wear = None
    last_presses = None
    grid = None  # the latest occupancy grid, undecoded: (decoder key, schema, raw bytes, t)
    times, sizes, types = {}, {}, {}
    last_traffic = last_sema = -1e18
    traffic_counts = []
    with open(path, "rb") as f:
        reader = make_reader(f)
        summary = reader.get_summary()
        start_ns = summary.statistics.message_start_time if summary and summary.statistics else None
        end_ns = summary.statistics.message_end_time if summary and summary.statistics else None
        chunk_info = None
        if summary and summary.chunk_indexes:
            chunk_info = {"chunks": len(summary.chunk_indexes),
                          "compression": sorted({c.compression or "none" for c in summary.chunk_indexes}),
                          "compressed_bytes": int(sum(c.compressed_size for c in summary.chunk_indexes)),
                          "uncompressed_bytes": int(sum(c.uncompressed_size for c in summary.chunk_indexes))}
        n_seen = 0
        for schema, channel, message in reader.iter_messages():
            topic = channel.topic
            t = message.log_time / 1e9
            times.setdefault(topic, []).append(t)
            sizes[topic] = sizes.get(topic, 0) + len(message.data)
            types.setdefault(topic, schema.name if schema else "")
            n_seen += 1
            if progress and n_seen % 200000 == 0 and start_ns and end_ns:
                progress((message.log_time - start_ns) / max(1, end_ns - start_ns))
            if topic == TRAFFIC:
                if t - last_traffic < traffic_dt_s:
                    continue
                last_traffic = t
            elif topic == SEMAPHORES:
                if t - last_sema < semaphore_dt_s:
                    continue
                last_sema = t
            elif topic == OCCUPANCY:
                grid = (channel.id, channel.message_encoding, schema, message.data, t)
                continue
            elif topic not in (VEHICLE, POSE, TRAILER, ACTUATION, DRIVE_STATE, POWERTRAIN, ASSIST, BEHAVIOR, STOP,
                               TURN_SIGNAL, ACTIVATE, POLICY, LANE, DIAGNOSTICS, IMU, YARD_STATUS, GAME_EVENTS,
                               STATUS, TRAILERS, PLANNER_DEBUG, ROUTE, LANE_FILE, DRIVE_COMMAND):
                continue
            key = channel.id
            if key not in decoders:
                decoders[key] = factory.decoder_for(channel.message_encoding, schema)
            m = decoders[key](message.data)
            if topic == VEHICLE:
                a = list(m.acceleration_base_mps2)
                w = list(m.angular_velocity_base_radps)
                g["vehicle"].add(t=t, paused=bool(m.paused), speed=m.speed_mps, steering=m.steering, throttle=m.throttle,
                                 brake=m.brake, ax=a[0], ay=a[1], wz=w[2], sim_us=float(m.simulation_time_us))
            elif topic == POSE:
                p = m.pose
                g["pose"].add(t=t, x=p.position.x, y=p.position.y, z=p.position.z, yaw=_yaw(p.orientation))
            elif topic == TRAILER:
                p = m.pose
                g["trailer"].add(t=t, x=p.position.x, y=p.position.y, yaw=_yaw(p.orientation))
            elif topic == ACTUATION:
                g["actuation"].add(t=t, steering_input=m.steering_input, throttle_input=m.throttle_input,
                                   brake_input=m.brake_input, steering_applied=m.steering_applied,
                                   throttle_applied=m.throttle_applied, brake_applied=m.brake_applied,
                                   gear=float(m.engine_gear) if m.engine_gear_available else math.nan,
                                   displayed_gear=float(m.displayed_gear) if m.displayed_gear_available else math.nan)
            elif topic == DRIVE_STATE:
                reason = m.reason if m.reason in DRIVE_REASONS else "other"
                g["drive"].add(t=t, armed=bool(m.armed), active=bool(m.active), reason=float(DRIVE_REASONS.index(reason)),
                               axes=float(m.axes), steering_manual=m.steering_manual, throttle_manual=m.throttle_manual,
                               brake_manual=m.brake_manual, steering_command=m.steering_command,
                               throttle_command=m.throttle_command, brake_command=m.brake_command,
                               epoch=float(m.epoch), error=1.0 if m.error else 0.0)
            elif topic == POWERTRAIN:
                g["powertrain"].add(t=t, speed_limit=m.speed_limit_mps, cruise=m.cruise_control_mps,
                                    blinker_left=bool(m.turn_signal_left), blinker_right=bool(m.turn_signal_right),
                                    retarder_step=float(m.retarder_step), parking_brake=bool(m.parking_brake),
                                    engine_rpm=m.engine_rpm, gear_ratio=m.gear_ratio)
            elif topic == ASSIST:
                row = {"t": t}
                for k in ASSIST_FIELDS:
                    v = getattr(m, k, math.nan)
                    row[k] = float(v) if not isinstance(v, bool) else bool(v)
                row["lead_id"] = int(m.lead_id)
                row["lane_path_id"] = int(m.lane_path_id)
                g["assist"].add(**row)
            elif topic == BEHAVIOR:
                state = m.fsm_state[m.fsm_active] if 0 <= m.fsm_active < len(m.fsm_state) else ""
                g["behavior"].add(t=t, decision=m.decision, fsm_active=float(m.fsm_active), fsm_state=state,
                                  fsm_note=m.fsm_note, shadow=bool(m.shadow))
            elif topic == STOP:
                g["stop"].add(t=t, path_id=int(m.path_id), s=m.s, reason=float(m.reason), prefab_uid=int(m.prefab_uid),
                              number=float(m.number))
            elif topic == TURN_SIGNAL:
                g["turn_signal"].add(t=t, data=float(m.data))
            elif topic == ACTIVATE:
                g["activate"].add(t=t, data=float(m.data))
            elif topic == POLICY:
                try:
                    d = json.loads(m.data)
                except ValueError:
                    d = {}
                logits = d.get("logits") or []
                bad = any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in logits)
                counts = d.get("counts") or {}
                obs = d.get("obs") or []
                bad_obs = ",".join(str(i) for i, v in enumerate(obs)
                                   if not isinstance(v, (int, float)) or not math.isfinite(v))
                g["policy"].add(t=t, ok=bool(d.get("ok", False)), action=float(d.get("action", -1) if d.get("action") is not None else -1),
                                agree=bool(d.get("agree", False)), bad_logits=bool(bad) or not logits,
                                failed=float(counts.get("failed", 0) or 0), error=str(d.get("error", "") or ""),
                                mode=str(d.get("mode", "")), bad_obs=bad_obs)
            elif topic == DIAGNOSTICS:
                v = _diag_values(m)
                if v:
                    row = {"t": t}
                    for k in ("level", "rejected_commands", "stale_commands", "rejected_signal_presses",
                              "rejected_activate_presses", "rejected_overlay_paths", "command_age_max_ms",
                              "slow_publishes", "queue_dropped", "state_dropped", "mixed_frame_lidars"):
                        row[k] = float(v.get(k, math.nan)) if not isinstance(v.get(k), str) else math.nan
                    g["diag"].add(**row)
            elif topic == IMU:
                a = m.linear_acceleration
                g["imu"].add(t=t, ax=a.x, ay=a.y, az=a.z, wz=m.angular_velocity.z)
            elif topic == YARD_STATUS:
                try:
                    d = json.loads(m.data)
                except ValueError:
                    continue
                g["yard"].add(t=t, **al.yard_status_row(d))
            elif topic == GAME_EVENTS:
                try:
                    d = json.loads(m.data)
                except ValueError:
                    continue
                g["game_event"].add(t=t, id=str(d.get("id", "")), attributes=json.dumps(d.get("attributes") or {}))
            elif topic == STATUS:
                g["status"].add(t=t, **{k: float(getattr(m, k, math.nan)) for k in WEAR_FIELDS},
                                navigation_distance_m=float(m.navigation_distance_m))
            elif topic == TRAILERS:
                # Summed over the trailers; a row only when a value changes (the topic comes at 60 Hz).
                wear = sum(float(getattr(tr, k, 0.0)) for tr in m.trailers for k in ("wear_body", "wear_chassis"))
                cargo = sum(float(getattr(tr, "cargo_damage", 0.0)) for tr in m.trailers)
                if last_trailer_wear != (wear, cargo):
                    g["trailer_wear"].add(t=t, wear=wear, cargo_damage=cargo, count=float(len(m.trailers)))
                    last_trailer_wear = (wear, cargo)
            elif topic == PLANNER_DEBUG:
                try:
                    d = json.loads(m.data)
                except ValueError:
                    continue
                row = al.planner_debug_row(d)
                g["pdebug"].add(t=t, **row)
                if row["ob_started"] and grid is not None:
                    key, enc, gschema, raw, tg = grid
                    if key not in decoders:
                        decoders[key] = factory.decoder_for(enc, gschema)
                    xs, ys = al.grid_cells(decoders[key](raw), al.GRID_UNEXPLAINED)
                    obstacle_cells.add(t, x=xs, y=ys, grid_t=[tg] * len(xs))
            elif topic == ROUTE:
                try:
                    d = json.loads(m.data)
                except ValueError:
                    continue
                r = al.route_file_row(d)
                if r is None:
                    continue
                row, line = r
                g["route"].add(t=t, **row)
                route_line.add(t, x=[p[0] for p in line], y=[p[1] for p in line])
            elif topic == DRIVE_COMMAND:
                # The toll payment presses the relay passes on (a row only when the count changes).
                if last_presses != m.activate_presses:
                    g["command"].add(t=t, activate_presses=float(m.activate_presses))
                    last_presses = m.activate_presses
            elif topic == LANE_FILE:
                row = al.lane_file_row(m.data)
                if row is not None:
                    g["lane_file"].add(t=t, **row)
            elif topic == TRAFFIC:
                if not m.available:
                    traffic.add(t, id=[], x=[], y=[], yaw=[], speed=[], length=[], width=[], z=[], height=[], towed_by=[],
                                kind=[])
                    continue
                n = len(m.id)
                traffic_counts.append(n)

                def col(values, default=math.nan):
                    values = list(values)
                    return values if len(values) == n else [default] * n
                traffic.add(t, id=list(m.id), x=list(m.x), y=list(m.y), yaw=list(m.yaw), speed=list(m.speed_mps),
                            length=list(m.length_m), width=list(m.width_m), z=col(m.z), height=col(m.height_m),
                            towed_by=col(m.towed_by, 0), kind=col(m.kind, ""))
            elif topic == SEMAPHORES:
                if not m.available:
                    continue
                n = len(m.number)
                type_raw = list(m.type_raw)
                semaphores.add(t, prefab_uid=list(m.prefab_uid), number=list(m.number), kind=list(m.kind),
                               x=list(m.x), y=list(m.y), state=list(m.state), time_remaining=list(m.time_remaining_s),
                               type_raw=type_raw if len(type_raw) == n else [math.nan] * n)
            elif topic == LANE:
                lane.add(t, x=[p.pose.position.x for p in m.poses], y=[p.pose.position.y for p in m.poses])
    out = {}
    for name, group in g.items():
        group.arrays(name, out)
    traffic.arrays("traffic", out, kinds=("kind",))
    semaphores.arrays("semaphores", out)
    lane.arrays("lane", out)
    route_line.arrays("route_line", out)
    obstacle_cells.arrays("obstacle_cells", out)
    topics = sorted(times)
    for i, topic in enumerate(topics):
        out[f"topic_times/{i}"] = np.asarray(times[topic], dtype=float)
    meta = {
        "version": CACHE_VERSION,
        "file": str(path),
        "file_bytes": path.stat().st_size,
        "start_ns": int(start_ns) if start_ns is not None else None,
        "end_ns": int(end_ns) if end_ns is not None else None,
        "topics": [{"topic": tp, "type": types[tp], "count": len(times[tp]), "bytes": int(sizes[tp])} for tp in topics],
        "chunks": chunk_info,
        "traffic_entries_mean": float(np.mean(traffic_counts)) if traffic_counts else 0.0,
        "traffic_entries_max": int(max(traffic_counts)) if traffic_counts else 0,
        "traffic_dt_s": traffic_dt_s,
        "semaphore_dt_s": semaphore_dt_s,
    }
    out["meta"] = np.asarray(json.dumps(meta))
    return out


def read_frames(path, wanted, tol_ns=2000):
    """Compressed images of a few messages: wanted {topic: log times (s, as in "topic_times/i")}. Only
    the chunks that hold those messages are read (the summary's chunk index: each chunk's time span and
    the channels in it). Returns {topic: {wanted time: (format, jpeg bytes)}}; a time not found is left
    out."""
    from mcap.data_stream import ReadDataStream
    from mcap.reader import make_reader
    from mcap.records import Chunk, Message
    from mcap.stream_reader import breakup_chunk
    from mcap_ros2.decoder import DecoderFactory

    out = {topic: {} for topic in wanted}
    with open(path, "rb") as f:
        summary = make_reader(f).get_summary()
        if summary is None or not summary.chunk_indexes:
            return out
        by_topic = {ch.topic: cid for cid, ch in summary.channels.items()}
        targets = {}
        chunks = set()
        for topic, times in wanted.items():
            cid = by_topic.get(topic)
            if cid is None or not len(times):
                continue
            want_s = np.unique(np.asarray(times, dtype=float))
            want_ns = np.round(want_s * 1e9).astype(np.int64)
            targets[cid] = (topic, want_ns, want_s)
            idx = [ci for ci in summary.chunk_indexes if cid in ci.message_index_offsets]
            starts = np.array([ci.message_start_time for ci in idx], dtype=np.int64)
            ends = np.array([ci.message_end_time for ci in idx], dtype=np.int64)
            for w in want_ns:
                k = int(np.searchsorted(starts, w + tol_ns, side="right")) - 1
                for j in range(k, max(-1, k - 4), -1):
                    if ends[j] >= w - tol_ns:
                        chunks.add(idx[j].chunk_start_offset)
        decoders = {}
        factory = DecoderFactory()
        for offset in sorted(chunks):
            f.seek(offset + 1 + 8)
            chunk = Chunk.read(ReadDataStream(f))
            for rec in breakup_chunk(chunk, validate_crc=False):
                if not isinstance(rec, Message) or rec.channel_id not in targets:
                    continue
                topic, want_ns, want_s = targets[rec.channel_id]
                j = int(np.searchsorted(want_ns, rec.log_time))
                hit = [i for i in (j - 1, j) if 0 <= i < len(want_ns) and abs(int(want_ns[i]) - rec.log_time) <= tol_ns]
                if not hit:
                    continue
                if rec.channel_id not in decoders:
                    ch = summary.channels[rec.channel_id]
                    decoders[rec.channel_id] = factory.decoder_for(ch.message_encoding, summary.schemas.get(ch.schema_id))
                m = decoders[rec.channel_id](rec.data)
                out[topic][float(want_s[hit[0]])] = (str(m.format), bytes(m.data))
    return out


def save(data, path):
    np.savez_compressed(path, **{k.replace("/", "__"): v for k, v in data.items()})


def load(path):
    with np.load(path, allow_pickle=False) as z:
        data = {k.replace("__", "/"): z[k] for k in z.files}
    meta = json.loads(str(data["meta"]))
    if meta.get("version") != CACHE_VERSION:
        raise ValueError(f"cache version {meta.get('version')} (want {CACHE_VERSION})")
    return data


def meta_of(data):
    return json.loads(str(data["meta"]))
