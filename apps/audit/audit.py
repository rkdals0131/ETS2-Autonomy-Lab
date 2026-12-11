"""Drive recording audit: finds what went wrong in a drive from its recording (MCAP bag) and the
launcher's logs, without ROS or the game, and estimates why each disengagement happened.

    apps/learn/.venv-cuda/Scripts/python apps/audit/audit.py bridge/recordings/20261201-110804-0631f3b5
    ... --logs bridge/recordings/logs/20261201-110751 --out apps/audit/out/drive3
    ... --replay apps/replay/out/drive1-rules   (also audit a planner replay's decisions)

Writes to --out (default apps/audit/out/<recording>): summary.md (by severity, every disengagement
with its estimated reason), anomalies.csv (all), figures/*.png (the top items), where/*.png (where the
truck drove over the whole drive), cameras/*.jpg (camera contact sheets), stats.json, and
signals.npz (the arrays read from the bag; the next run reuses it unless --no-cache). What it looks
for and the thresholds: README.md.
"""
import argparse
import json
import math
from pathlib import Path
import re
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(HERE))

import audit_lib as al  # noqa: E402
import audit_detect as dt  # noqa: E402
import audit_disengage as dg  # noqa: E402
import audit_link as lk  # noqa: E402
import audit_report as rp  # noqa: E402
import audit_toll as at  # noqa: E402


def find_bag(recording):
    p = Path(recording)
    if p.is_file():
        return p
    for folder in (p / "bag", p):
        files = sorted(folder.glob("*.mcap"))
        if files:
            return files[0]
    raise FileNotFoundError(f"no .mcap under {p}")


def load_signals(bag, out, use_cache=True, traffic_dt=0.1):
    import audit_bag as br
    cache = out / "signals.npz"
    if use_cache and cache.exists():
        try:
            data = br.load(cache)
            meta = br.meta_of(data)
            if meta.get("file_bytes") == bag.stat().st_size and Path(meta.get("file", "")).name == bag.name \
                    and meta.get("traffic_dt_s") == traffic_dt:
                print(f"cache: {cache}")
                return data
        except (ValueError, KeyError, OSError) as e:
            print(f"cache not used: {e}")
    t0 = time.time()
    print(f"reading {bag} ...", flush=True)
    data = br.read_bag(bag, traffic_dt_s=traffic_dt, progress=lambda f: print(f"  {100 * f:.0f}% {time.time() - t0:.0f} s", flush=True))
    br.save(data, cache)
    print(f"read in {time.time() - t0:.0f} s, cache {cache}")
    return data


def read_logs(folder, t_ref):
    if folder is None:
        return dt.Logs()
    folder = Path(folder)

    def text(name):
        p = folder / name
        return p.read_text(encoding="utf-8", errors="replace") if p.exists() else ""
    raw = {name: al.parse_log(text(f"{name}.log"), t_ref) for name in ("drive", "follow", "planner", "relay", "param", "launcher")}
    return dt.Logs(drive=al.parse_drive_log(raw["drive"]), follow=al.parse_follow_log(raw["follow"]),
                   planner=al.parse_planner_log(raw["planner"]), disengage=al.parse_jsonl(text("disengage.jsonl")),
                   relay=al.parse_relay_log(raw["relay"]), param=al.plain_errors(raw["param"]), raw=raw)


def replay_signals(data, folder):
    """The recording's arrays with the planner's topics replaced by a replay's outputs."""
    rows = []
    with open(Path(folder) / "outputs.jsonl", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    states = ("Idle", "Signal", "WaitGap", "Execute", "Done", "Abort")
    rep = al.replay_arrays(rows, states)
    merged = {k: v for k, v in data.items() if not k.split("/")[0] in ("behavior", "stop", "turn_signal", "activate")}
    merged.update(rep)
    sig = dt.Signals(merged)
    # The replay's lane file copies (its provider's path ids), for distances to its stops.
    lanes = {}
    for p in sorted((Path(folder) / "lanes").glob("*.json")):
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except (ValueError, OSError):
            continue
        pts = d.get("points") or []
        if len(pts) >= 2 and "path_id" in d:
            lanes.setdefault(int(d["path_id"]), []).append((float(d.get("start_s", 0.0)), al.Polyline(pts)))
    sig.lanes = lanes
    return sig


def run(recording, logs_dir=None, out=None, replay=None, use_cache=True, figures=20, map_objects=None):
    recording = Path(recording).resolve()
    bag = find_bag(recording)
    name = recording.name if recording.is_dir() else recording.parent.parent.name
    out = Path(out) if out else HERE / "out" / name
    out.mkdir(parents=True, exist_ok=True)
    data = load_signals(bag, out, use_cache)
    sig = dt.Signals(data)
    if logs_dir is None:
        root = recording.parent / "logs"
        if root.is_dir():
            found = al.find_logs_folder([p.name for p in root.iterdir() if p.is_dir()], name)
            logs_dir = root / found if found else None
    logs = read_logs(logs_dir, sig.start)
    print(f"logs: {logs_dir or 'none'}")

    an = []
    an += dt.collisions(sig)
    an += lk.damage(sig)
    an += dt.blocked(sig)
    an += dt.reversing(sig)
    contacts, gaps = dt.traffic_contacts(sig)
    an += contacts
    an += dt.hitch(sig)
    an += dt.lateral(sig)
    an += dt.longitudinal(sig)
    an += dt.unexplained_stops(sig)
    an += dt.lane_end_risk(sig)
    an += dt.stops(sig)
    an += dt.decisions(sig)
    an += dt.lane_changes(sig)
    an += dt.policy(sig, logs)
    an += dt.provider(sig, logs)
    an += dt.loops(sig)
    an += lane_change_logs(logs)
    an += dt.lane_path_mismatch(sig, logs)
    an += dt.unknown_state_stops(sig, logs)
    an = cross_check(an)
    lk.separate_collisions(an, sig, lk._episodes(sig, logs), gaps)
    if map_objects is None:
        map_objects = ROOT / "research" / "map_objects" / "out" / name / "map_objects.json"
    objects = lk.load_map_objects(map_objects)
    print(f"map objects: {len(objects)} footprints" + (f" ({map_objects})" if objects else " (none; research/map_objects/map_objects.py makes them)"))
    lk.map_object_causes(an, sig, objects)
    an += lk.route_revisions(an, sig)
    dt.explain_stops(an, logs)
    dt.explain_emergencies(an, sig, logs)
    dt.no_steer(an, al.no_steer_episodes(logs.drive["events"]), sig.end)
    # One log folder can cover several recordings: only this recording's window counts.
    sessions, outside_dis = dg.in_window(dg.sessions(sig, logs), sig.start, sig.end)
    obstacles, _ = lk.obstacle_stops(an, sig, logs, sessions)
    an += obstacles
    yards = dg.yard_windows(sessions, sig.end)
    an, outside = dt.in_bag(an, sig.start, sig.end)
    an, in_yard = dt.outside_yard(an, yards)
    dis, contexts, _ = dg.disengagements(sig, logs, an, sessions, in_yard)
    an += dis
    health, n = dt.in_bag(dt.data_health(sig, logs), sig.start, sig.end)
    outside += n
    health, more = dt.outside_yard(health, yards)
    in_yard += more
    an += health
    if replay:
        rsig = replay_signals(data, replay)
        extra = dt.stops(rsig) + dt.decisions(rsig)
        for a in extra:
            a["title"] = "[재생] " + a["title"]
            a["kind"] = a["kind"]
            a["group"] = "replay"
        an += extra
    rp.locate(an, sig)
    ranked = rp.rank(an)
    for c, a in zip(contexts, dis):
        c["anomaly"] = a
    # Figures: every disengagement but pauses, then the top plottable items.
    fig_dir = out / "figures"
    fig_dir.mkdir(exist_ok=True)
    for old in fig_dir.glob("*.png"):
        old.unlink()
    import audit_plots as plots
    chosen = [a for a in ranked if a["kind"] == "disengage" and a["severity"] == 1]
    chosen += [a for a in ranked if a["plot"] and a["kind"] != "disengage" and a["severity"] <= 2][:max(0, figures - len(chosen))]
    for k, a in enumerate(sorted(chosen, key=lambda a: a["t0"]), 1):
        fname = f"figures/{k:02d}-{al.clock_text(a['t0'], 0).replace(':', '')}-{a['kind']}.png"
        try:
            plots.figure(sig, a, out / fname)
            a["figure"] = fname
        except Exception as e:  # a figure must not stop the report
            print(f"figure {fname} failed: {e}")
    for c in contexts:
        c["figure"] = c["anomaly"].get("figure")
    import audit_camera as cam
    import audit_where as aw
    t_raw = time.time()
    where = aw.figures(sig, logs, out / "where")
    t_cam = time.time()
    print(f"where the truck drove: {len(where)} pages in {t_cam - t_raw:.1f} s")
    cam_rows, n_frames, cam_note = cam.sheets(sig, logs, bag, out / "cameras")
    print(f"camera sheets: {len(cam_rows)} sheets, {n_frames} frames in {time.time() - t_cam:.1f} s")
    raw = {"where": where, "cameras": cam_rows, "frames": n_frames, "note": cam_note}
    tolls = at.plazas(sig, logs)
    print(f"toll plazas passed: {len(tolls)}")
    st = rp.stats(sig, logs, sessions)
    st["outside_disengagements"], st["outside_anomalies"], st["yard_left_out"] = outside_dis, outside, len(in_yard)
    yard_rows = [dg.yard_summary(sig, logs, s, an, in_yard) for s in sessions if s.get("yard")]
    rows, mb_min, file_mb_min = dt.sizes(sig)
    info = {"bag": str(bag), "logs": str(logs_dir) if logs_dir else "", "replay": str(replay) if replay else "",
            "start": sig.start, "end": sig.end, "chunks": sig.meta.get("chunks"),
            "traffic_entries_mean": sig.meta.get("traffic_entries_mean"), "traffic_entries_max": sig.meta.get("traffic_entries_max")}
    (out / "summary.md").write_text(rp.summary_md(name, info, st, ranked, contexts, rows, mb_min, file_mb_min, yards=yard_rows,
                                                   raw=raw, tolls=at.markdown(tolls)),
                                    encoding="utf-8", newline="\n")
    (out / "anomalies.csv").write_text(rp.csv_text(ranked, sig.start), encoding="utf-8-sig", newline="\n")
    summary = {"recording": name, "stats": st, "mb_per_min": mb_min, "file_mb_per_min": file_mb_min,
               "counts": {f"{a}": n for a, n in sorted(__import__('collections').Counter(x['kind'] for x in ranked).items())},
               "disengagements": [{"time": al.clock_text(c["t"]), "reason": c["reason"], "cause": c["candidates"][0][0],
                                   "confidence": c["candidates"][0][1], "rule": c["candidates"][0][2],
                                   "others": [w for w, _, _ in c["candidates"][1:]]} for c in contexts],
               "yard": [{"start": al.clock_text(y["start"]), "end": al.clock_text(y["end"]), "task": y["task"], "target": y["target"],
                         "duration_s": y["duration_s"], "distance_m": y["distance_m"], "reverse_s": y["reverse_s"],
                         "park_dist_m": y["park_dist_m"], "park_yaw_deg": y["park_yaw_deg"], "outcome": y["reason"],
                         "detail": y["detail"], "left_out": y["left_out"]} for y in yard_rows],
               "toll_plazas": [{**p, "t0": al.clock_text(p["t0"]), "t1": al.clock_text(p["t1"])} for p in tolls]}
    (out / "stats.json").write_text(json.dumps(summary, indent=1, ensure_ascii=False, default=_json), encoding="utf-8", newline="\n")
    print(f"{len(ranked)} anomalies, {len(contexts)} disengagements -> {out}")
    return ranked, contexts, st


def _json(v):
    if isinstance(v, float) and not math.isfinite(v):
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        return str(v)


def cross_check(an):
    """Findings that confirm or repeat each other: a box overlap and a brakeless hard stop within 1 s are
    one contact (both get the other's numbers, confidence high); a lateral acceleration around a
    collision is its jolt, not a curve taken fast; a state machine Abort within 1.5 s of a
    drive.log "request withdrawn" is the same event (the log line, with its waiting reason, stays)."""
    collisions = [a for a in an if a["kind"] == "collision"]
    for a in an:
        if a["kind"] == "contact" and a["severity"] == 1:
            near = [c for c in collisions if abs(c["t0"] - a["t0"]) <= 1.0]
            if near:
                a["confidence"] = "high"
                a["evidence"] += f"; 같은 때 브레이크 없는 감속 {near[0]['evidence'].split(',')[0]}"
                for c in near:
                    c["cause"] = "교통 차량과 접촉(GT 상자 겹침이 같은 때)"
                    c["confidence"] = "high"
                    c["severity"] = 1
    for a in an:
        if a["kind"] == "lateral_accel":
            hit = [c for c in collisions if a["t0"] - 0.5 <= c["t0"] <= a["t1"] + 0.5]
            if hit and "부딪힘" not in a["cause"]:
                a["cause"] = f"충돌({al.clock_text(hit[0]['t0'])})과 같은 때의 흔들림(곡선 속도가 아님)"
    withdrawn = [a["t0"] for a in an if a["kind"] == "lane_change_withdrawn"]
    return [a for a in an if not (a["kind"] == "lane_change_abort" and a["title"].startswith("차선 변경 중단(상태기계")
                                  and any(abs(a["t0"] - w) <= 1.5 for w in withdrawn))]


def lane_change_logs(logs):
    """drive.log: lane changes withdrawn (the request ended without a lane change) and started ones that
    did not finish within 15 s."""
    out = []
    ev = logs.drive["events"]
    for i, (t, body) in enumerate(ev):
        if body.startswith("LCC: searching for a lane"):
            out.append(dt.anomaly("lane_search", 3, t, t, "LCC가 차로를 찾는 중(트럭이 차로를 벗어남)", body[len("LCC: "):],
                                  "운전자 조향으로 차로를 벗어났거나 차로가 트럭 밑에서 바뀜", "high",
                                  logs=[f"drive.log {al.clock_text(t, 3)} {body}"], score=1.0, plot=False))
        if body.startswith("Lane change request withdrawn"):
            waits = [b for tt, b in ev[max(0, i - 40):i] if b.startswith("Lane change to the") and "waits" in b and t - tt < 15]
            why = waits[-1].split("waits: ", 1)[-1] if waits else "이유 줄 없음"
            asked = [d for tt, d in logs.planner["decisions"] if t - 15 <= tt <= t and d.startswith("lane change ")]
            m = re.match(r"^lane change \w+ \(([^)]*)\)", asked[-1]) if asked else None
            who = ("운전자 깜빡이" if m.group(1) == "driver" else f"planner {m.group(1)}") if m else "누가 냈는지 모름"
            out.append(dt.anomaly("lane_change_withdrawn", 3, t, t, f"차선 변경 요청 철회({who})", f"마지막 기다림 이유: {why}",
                                  "옆 차로가 없거나 곧 합류·분기, 또는 깜빡이를 끔", "high", logs=[f"drive.log {al.clock_text(t, 3)} {body}"]
                                  + ([f"drive.log ... {waits[-1]}"] if waits else []), score=0.5, plot=False))
        m = body.startswith("Lane change to the") and " over " in body
        if m:
            done = [b for tt, b in ev[i + 1:i + 60] if b.endswith(" done") and tt - t < 15]
            if not done:
                out.append(dt.anomaly("lane_change_abort", 3, t, t + 15, "시작한 차선 변경이 15 s 안에 끝나지 않음", body,
                                      "운전자 개입이나 해제로 끊김", "medium", logs=[f"drive.log {al.clock_text(t, 3)} {body}"], score=1.0))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", help="recording folder (with bag/) or .mcap file")
    ap.add_argument("--logs", help="the launcher's log folder (default: found from the recording's time)")
    ap.add_argument("--out", help="output folder (default apps/audit/out/<recording>)")
    ap.add_argument("--replay", help="a planner replay's output folder (apps/replay/out/...) to audit its decisions too")
    ap.add_argument("--no-cache", action="store_true", help="read the bag again even when signals.npz is there")
    ap.add_argument("--figures", type=int, default=20, help="how many figures (disengagements first)")
    ap.add_argument("--map-objects", help="map object footprints (default research/map_objects/out/<recording>/map_objects.json)")
    args = ap.parse_args()
    run(args.recording, args.logs, args.out, args.replay, not args.no_cache, args.figures, args.map_objects)


if __name__ == "__main__":
    main()
