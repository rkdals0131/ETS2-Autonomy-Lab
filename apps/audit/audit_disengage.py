"""Why the assistance turned off (apps/audit): the sessions and disengagements of a drive (drive.log,
disengage.jsonl, else the relay's DriveState), each disengagement's context in the seconds before and
after it, and rules that estimate the most likely reason with how sure they are. Pure: works on
audit_detect.Signals, audit_detect.Logs and the anomalies the other detectors found.
"""
import collections
from datetime import datetime
import json
import math
import re

import numpy as np

import audit_lib as al
import audit_detect as dt
import audit_link as lk

# The player turning the assistance off counts as an intervention, by the game's cruise button or by
# the autopilot's pad combination alike (decided 2026-12-02: the same act).
DRIVER_REASONS = ("driver_brake", "driver_steering", "driver_takeover", "cruise_button_off", "cruise_button_reengage", "pad_button_off")
REASON_KO = {"driver_brake": "운전자 브레이크", "driver_steering": "운전자 조향 3 s", "driver_takeover": "운전자 입력(loader 해제)",
             "cruise_button_off": "크루즈 버튼 끔", "cruise_button_reengage": "크루즈 버튼 다시 누름", "axes_disabled": "축 끔",
             "lane_end": "차로 끝", "game_paused": "게임 일시정지", "relay_release": "릴레이 해제", "node_stopped": "노드 멈춤",
             "acc_fault": "ACC 출력 오류", "error": "오류", "released": "해제(이유 모름)",
             # The autopilot's (P1-15, P1-16).
             "pad_button_off": "패드로 끔", "autopilot_start_failed": "자율주행 시작 실패", "destination_arrived": "목적지 도착",
             "autopilot_no_lane": "조향 없음: 세우고 넘김",
             "yard_done": "야드 작업 끝", "yard_idle": "야드 모드 끝", "yard_failed": "야드 작업 실패", "yard_aborted": "야드 작업 중단",
             "yard_cancelled": "야드 작업 취소", "yard_waiting": "야드 기다림"}
CONFIDENCE_KO = {"high": "높음", "medium": "중간", "low": "낮음"}
LANE_CHANGE_KO = {"took": "다른 path의 차로 파일을 씀", "other_path": "차로 파일이 다른 path 것이라 옛 차로를 붙듦",
                  "wide_turn": "크게 돌기 중 차로가 바뀜"}


def iso_local(text):
    """disengage.jsonl's "2026-12-01T11:10:30.756" (Korean local, no zone) as epoch seconds."""
    try:
        return datetime.fromisoformat(text).replace(tzinfo=al.KST).timestamp()
    except (TypeError, ValueError):
        return math.nan


def sessions(sig, logs):
    """Armed sessions: dicts start, end, set_kmh, reason, detail, kmh, line, source. From drive.log when it
    has them, else from the relay's DriveState (armed flag; the reason from its release reason)."""
    out = []
    if logs.drive["armed"] or logs.drive["disengaged"]:
        armed = list(logs.drive["armed"])
        for d in logs.drive["disengaged"]:
            starts = [a for a in armed if a[0] <= d["t"]]
            start, set_kmh = (starts[-1] if starts else (d["t"] - d["armed_s"], math.nan))
            armed = [a for a in armed if a[0] > d["t"]]
            out.append({"start": start, "end": d["t"], "set_kmh": set_kmh, "reason": d["reason"], "detail": d["detail"],
                        "kmh": d["kmh"], "line": d["line"], "last2s": d["last2s"], "source": "drive.log"})
        for a in armed:
            out.append({"start": a[0], "end": None, "set_kmh": a[1], "reason": "", "detail": "", "kmh": math.nan, "line": "",
                        "last2s": "", "source": "drive.log"})
        for e in logs.disengage:
            e["_t"] = iso_local(e.get("time"))
        # Disengagements disengage.jsonl has and drive.log's lines do not.
        for e in al.unmatched_disengagements(logs.disengage, [s["end"] for s in out if s["end"] is not None]):
            start = iso_local(e.get("session_start"))
            if not math.isfinite(start):
                start = e["_t"] - float(e.get("armed_s") or 0.0)
            out = [s for s in out if not (s["end"] is None and start - 1.5 <= s["start"] <= e["_t"])]
            out.append({"start": start, "end": e["_t"], "set_kmh": e.get("set_speed_kmh") or math.nan, "reason": e.get("reason", ""),
                        "detail": e.get("detail", ""), "kmh": math.nan, "line": "", "last2s": "", "source": "disengage.jsonl"})
        out.sort(key=lambda s: s["start"])
        yard_starts = logs.drive.get("yard_armed", [])
        for s in out:
            s["yard"] = s["reason"].startswith("yard_") or any(abs(t - s["start"]) < 0.05 for t in yard_starts)
            if s["end"] is None:
                continue
            match = [e for e in logs.disengage if abs(e["_t"] - s["end"]) < 1.0]
            s["jsonl"] = match[0] if match else None
        return out
    if not sig.has("drive"):
        return out
    t = sig.t("drive")
    armed = sig.f("drive", "armed").astype(bool)
    reasons = sig.f("drive", "reason")
    for a, b in al.runs(armed, t, 0.5, 0.2):
        end = t[b] if b + 1 < len(t) else None
        code = int(reasons[min(b + 1, len(t) - 1)])
        name = {3: "game_paused", 2: "driver_takeover"}.get(code, "released")
        v = sig.at("vehicle", "speed", t[b], 0.5)
        out.append({"start": t[a], "end": end, "set_kmh": math.nan, "reason": name if end else "", "detail": "relay state",
                    "kmh": v * 3.6 if math.isfinite(v) else math.nan, "line": "", "last2s": "", "source": "DriveState", "jsonl": None,
                    "yard": False})
    return out


def in_window(sessions_, start, end):
    """The sessions of one recording (start, end: its window) from those of the whole log folder, which can
    cover several recordings: (kept, outside) with outside the number of disengagements outside the window.
    A session still armed when the recording ended keeps end None."""
    kept, outside = [], 0
    for s in sessions_:
        e = s["end"]
        if e is not None and not start <= e <= end:
            outside += 1
            if e < start or s["start"] > end:
                continue
            s = dict(s, end=None, reason="", detail="")
        elif s["start"] > end:
            continue
        kept.append(s)
    return kept, outside


def yard_windows(sessions_, t_end):
    """(start, end) of the yard-mode sessions (end t_end while still armed)."""
    return [(s["start"], s["end"] if s["end"] is not None else t_end) for s in sessions_ if s.get("yard")]


def _onsets(sig, t, window=12.0):
    """The driver's inputs that led up to t: per input (steering, brake, throttle) the start of its
    activity run reaching to within 1 s of t, and its peak (steering signed, left positive)."""
    out = {}
    if not sig.has("drive"):
        return out
    a, b = sig.window("drive", t - window, t + 0.3)
    tt = sig.t("drive")[a:b]
    for key, field, thr in (("steering", "steering_manual", 0.1), ("brake", "brake_manual", 0.05), ("throttle", "throttle_manual", 0.05)):
        v = sig.f("drive", field)[a:b]
        rr = al.runs(np.abs(np.nan_to_num(v)) > thr, tt, 0.0, 1.5)
        rr = [r for r in rr if tt[r[1]] >= t - 1.0]
        if rr:
            i0, i1 = rr[-1]
            seg = v[i0:i1 + 1]
            peak = float(seg[int(np.nanargmax(np.abs(seg)))])
            out[key] = {"start": float(tt[i0]), "lead_s": float(t - tt[i0]), "peak": peak}
    return out


def divergence(sig, t, before=5.0, after=20.0, t_end=None):
    """How the truck's path from t - before to t + after (or t_end) left the lane it followed at
    t - before (/ets2/drive/lane): the largest distance (inside the lane's ends), when it first passed
    TH divergence_m, the heading difference at the end and the kind: "turned" (left it at an angle over
    20 deg), "side_lane" (parallel 2.5-5.5 m beside), "near" (stayed within the threshold), "beyond"
    (past the lane's ends) or None without data."""
    i = sig.ragged_index("lane", t - before, 3.0)
    if i is None:
        i = sig.ragged_index("lane", t, 3.0)
    if i is None or not sig.has("pose"):
        return None
    r = sig.ragged("lane", i, ("x", "y"))
    lane = al.Polyline(np.stack([r["x"], r["y"]], axis=1))
    t1 = t + after if t_end is None else min(t + after, t_end)
    a, b = sig.window("pose", t - before, t1)
    if b - a < 5:
        return None
    step = max(1, (b - a) // 150)
    pt, x, y, yaw = sig.t("pose")[a:b:step], sig.f("pose", "x")[a:b:step], sig.f("pose", "y")[a:b:step], sig.f("pose", "yaw")[a:b:step]
    dev, first, last_dh, inside_any, outside_after = 0.0, None, math.nan, False, False
    for k in range(len(pt)):
        s, lat, inside = lane.project(x[k], y[k])
        if not inside:
            if inside_any:
                outside_after = True
            continue
        inside_any = True
        dh = math.degrees(float(al.angle_diff(yaw[k], lane.heading_at(s))))
        if abs(lat) > dev:
            dev = abs(lat)
        if first is None and abs(lat) > dt.TH["divergence_m"]:
            first = float(pt[k])
        last_dh, last_lat = dh, lat
    if not inside_any:
        return {"kind": "beyond", "max_m": math.nan, "first": None, "heading_deg": math.nan}
    kind = "near"
    if dev > dt.TH["divergence_m"]:
        kind = "turned" if abs(last_dh) > 20 else ("side_lane" if 2.5 <= abs(last_lat) <= 5.5 else "drifted")
    elif outside_after:
        kind = "beyond"
    return {"kind": kind, "max_m": dev, "first": first, "heading_deg": last_dh, "lane_t": float(sig.t("lane")[i])}


def _turn_after(sig, t, length=60.0):
    """The truck's heading change (deg, left positive) over its next `length` m from t."""
    if not sig.has("pose"):
        return math.nan
    pt = sig.t("pose")
    i = int(np.searchsorted(pt, t))
    if i >= len(pt):
        return math.nan
    # Forward travel only: stop at the first reversing sample (a driver backing up says nothing of the way).
    j = min(len(pt), i + 3000)
    v = sig.many("vehicle", "speed", pt[i:j], 0.5, 0.0)
    back = np.where(v < -0.2)[0]
    j = i + int(back[0]) if len(back) else j
    x, y, yaw = sig.f("pose", "x")[i:j], sig.f("pose", "y")[i:j], sig.f("pose", "yaw")[i:j]
    if len(x) < 3:
        return math.nan
    dist = al.path_length(x, y)
    return al.heading_change(x, y, yaw, dist, 0.0, length)


def _lane_turn(sig, t, length=60.0):
    """The followed lane's heading change over `length` m ahead of the truck at t."""
    i = sig.ragged_index("lane", t, 3.0)
    if i is None:
        return math.nan
    r = sig.ragged("lane", i, ("x", "y"))
    lane = al.Polyline(np.stack([r["x"], r["y"]], axis=1))
    x, y, _ = sig.pose_at(t)
    if not math.isfinite(x):
        return math.nan
    s, _, _ = lane.project(x, y)
    if s + length > lane.length:
        return math.nan
    return math.degrees(float(al.angle_diff(lane.heading_at(s + length), lane.heading_at(s))))


def _near(an, kinds, t0, t1):
    return [a for a in an if a["kind"] in kinds and a["t1"] >= t0 and a["t0"] <= t1]


def _ahead(sig, t, x, y, max_m):
    """Whether (x, y) is within max_m of the truck at t and not behind it (or within 40 m)."""
    px, py, yaw = sig.pose_at(t, 1.0)
    if not (math.isfinite(px) and math.isfinite(x)):
        return False, math.nan
    d = math.hypot(x - px, y - py)
    along = (x - px) * math.cos(yaw) + (y - py) * math.sin(yaw)
    return (d <= max_m and (along > -10 or d < 40)), d


def context(sig, logs, s, anomalies, all_sessions):
    """The facts around one disengagement (session s) the rules use, and readable lines of them."""
    t = s["end"]
    c = {"t": t, "reason": s["reason"], "detail": s["detail"], "kmh": s["kmh"], "armed_s": t - s["start"], "set_kmh": s["set_kmh"]}
    c["onsets"] = _onsets(sig, t)
    c["collision"] = _near(anomalies, ("collision", "damage"), t - 8, t + 1.5)
    c["blocked"] = _near(anomalies, ("blocked",), t - 8, t + 1)
    c["reverse_before"] = [a for a in _near(anomalies, ("reverse",), t - 10, t) if a["t0"] < t]
    c["reverse_after"] = [a for a in _near(anomalies, ("reverse",), t, t + 20) if a["t0"] >= t - 0.5]
    nxt = [x for x in all_sessions if x["start"] > t]
    c["next_start"] = nxt[0]["start"] if nxt else None
    c["next_set_kmh"] = nxt[0]["set_kmh"] if nxt else math.nan
    c["divergence"] = divergence(sig, t, 5.0, 20.0, (c["next_start"] + 2.0) if c["next_start"] else None)
    c["turn_after"] = _turn_after(sig, t - 2.0)
    c["lane_turn"] = _lane_turn(sig, t - 2.0)
    c["remaining"] = sig.at("assist", "lane_remaining_m", t - 0.1, 0.5)
    a0, a1 = sig.window("assist", t - 10, t)
    c["remaining_min"] = float(np.nanmin(sig.f("assist", "lane_remaining_m")[a0:a1])) if a1 > a0 else math.nan
    st = [x for x in logs.follow["status"] if x[0] <= t and x[1].get("end_reason")]
    c["end_reason"] = st[-1][1].get("end_reason") if st else None
    # Route facts.
    c["route"] = dt._route_at(logs, t)
    c["mismatch"] = []
    for a in anomalies:
        if a["kind"] == "route_mismatch" and math.isfinite(a["x"]) and not a.get("stale"):
            ok, d = _ahead(sig, t, a["x"], a["y"], 300)
            if ok or abs(a["t1"] - t) < 20:
                c["mismatch"].append((a, d))
    c["route_off"] = []
    for a in anomalies:
        if a["kind"] not in ("route_off", "route_flip") or not math.isfinite(a["x"]) or a["t0"] > t + 0.5:
            continue  # only what the provider had decided by then
        close, _ = _ahead(sig, t, a["x"], a["y"], 250)
        in_session = s["start"] - 30 <= a["t1"] <= t + 5  # the truck got to it during this session
        if (a["severity"] == 2 and (close or in_session)) or (in_session and a["kind"] == "route_flip"):
            c["route_off"].append(a)
    c["route_off"].sort(key=lambda a: (a["kind"] != "route_flip", abs(a["t1"] - t)))
    near_recalc = _near(anomalies, ("route_recalc",), t - 40, t + 90)
    # A new revision on the route or to another destination is no departure (audit_link.route_revisions).
    departs = [a for a in near_recalc if a.get("route_verdict") not in ("on_route", "destination", "approaching", "new_route")]
    c["recalc"] = [a for a in departs if a["t0"] <= t + 0.5 and not a.get("moved")]
    c["recalc_after"] = [a for a in departs if a["t0"] > t + 0.5]
    c["obstacle"] = lk.obstacle_at(anomalies, t)
    c["junction_notes"] = [(tt, b) for tt, b in logs.drive["events"] if t - 15 <= tt <= t
                           and b.startswith("junction ") and ("no path keeps" in b or "wide turn" in b)]
    c["lane_ends"] = []
    pid_now = sig.at("assist", "lane_path_id", t - 0.3, 1.0)
    # The autopilot (drive.log's armed line of this session, P1-15).
    c["autopilot"] = any(b.startswith("Driving armed;") and "autopilot at" in b for tt, b in logs.drive["events"]
                         if s["start"] - 1.5 <= tt <= s["start"] + 1.5)
    for a in anomalies:
        if a["kind"] in ("lane_end", "lane_end_site") and math.isfinite(a["x"]):
            ok, d = _ahead(sig, t, a["x"], a["y"], 400)
            same_path = a.get("path_id") is not None and math.isfinite(pid_now) and int(a["path_id"]) == int(pid_now)
            if (same_path or (ok and not math.isfinite(pid_now))) and not (d > 300):
                c["lane_ends"].append((a, d))
    errs = [b for tt, b in logs.follow["other"] if tt <= t and b.startswith("game route:") and "unreadable" in b]
    c["route_error"] = errs[-1][len("game route: "):] if errs else ""
    c["no_curves"] = [a for a in _near(anomalies, ("no_curves",), t - 30, t + 1) if a["severity"] == 2]
    c["loop"] = _near(anomalies, ("loop",), t - 120, t + 1)
    c["lane_change"] = []
    if sig.has("assist"):
        lc = sig.f("assist", "lane_change_active")[a0:a1]
        if np.any(lc != 0):
            j = a0 + int(np.where(lc != 0)[0][0])
            c["lane_change"] = [(float(sig.t("assist")[j]), int(sig.f("assist", "lane_change_active")[j]))]
    c["lane_change_logs"] = [(tt, b) for tt, b in logs.drive["events"] if t - 12 <= tt <= t and b.startswith("Lane change")]
    c["blinker"] = 0
    if sig.has("powertrain"):
        p0, p1 = sig.window("powertrain", t - 5, t + 0.2)
        left = sig.f("powertrain", "blinker_left")[p0:p1]
        right = sig.f("powertrain", "blinker_right")[p0:p1]
        by = sig.many("assist", "turn_signal_by", sig.t("powertrain")[p0:p1], 0.3, 0)
        drv = by != 2
        c["blinker"] = -1 if np.any(left & drv) else (1 if np.any(right & drv) else 0)
    c["late_stop"] = _near(anomalies, ("late_stop",), t - 12, t)
    c["stop_passed"] = _near(anomalies, ("stop_passed",), t - 10, t + 1)
    c["lead"], c["stop_line_emergency"] = lead_findings(_near(anomalies, ("lead_gap", "acc_emergency"), t - 10, t))
    c["overspeed"] = _near(anomalies, ("overspeed",), t - 10, t)
    c["lcc_error"] = _near(anomalies, ("lcc_error", "offset_jump"), t - 10, t)
    c["yields"] = len(_near(anomalies, ("lcc_yield",), t - 20, t))
    c["contact"] = [a for a in _near(anomalies, ("contact",), t - 8, t + 1) if a["severity"] == 1]
    c["stops"] = [e for e in dt.stop_episodes(sig) if e["end"] >= t - 10 and e["start"] <= t]
    c["driver_throttle_s"] = 0.0
    if sig.has("assist") and a1 > a0:
        drv = sig.f("assist", "driver_throttle")[a0:a1].astype(bool)
        tt = sig.t("assist")[a0:a1]
        c["driver_throttle_s"] = float(sum(tt[b] - tt[a] for a, b in al.runs(drv, tt)))
    c["limit_kmh"] = sig.at("powertrain", "speed_limit", t - 0.5, 1.0) * 3.6
    c["set_now_kmh"] = sig.at("assist", "set_speed_mps", t - 0.2, 0.5) * 3.6
    c["decision"] = str(sig.at("behavior", "decision", t - 0.3, 1.0, ""))
    c["lcc_state"] = sig.at("assist", "lcc_state", t - 0.2, 0.5)
    c["offset_max"] = float(np.nanmax(np.abs(sig.f("assist", "lateral_offset_m")[a0:a1]))) if a1 > a0 else math.nan
    if a1 > a0:
        off = sig.f("assist", "lateral_offset_m")[a0:a1]
        c["offset_signed"] = float(off[int(np.nanargmax(np.abs(off)))])
    else:
        c["offset_signed"] = 0.0
    thr = c["onsets"].get("throttle")
    t_from = thr["start"] if thr else t - 10
    v0 = sig.at("vehicle", "speed", t_from, 0.5)
    c["speed_before"] = v0 * 3.6 if math.isfinite(v0) else math.nan
    c["lat_accel"] = _near(anomalies, ("lateral_accel",), t - 6, t + 1)
    ev = logs.drive["events"]
    c["yard_no_job"] = any(b.startswith("Yard: nothing to start") and "(no job)" in b for tt, b in ev if s["start"] - 2.0 <= tt <= s["start"] + 1.0)
    c["lane_far_m"] = al.lane_far_m(c["detail"])
    if not math.isfinite(c["lane_far_m"]):
        far = [al.lane_far_m(b) for tt, b in ev if s["start"] <= tt <= t and "lane file is" in b]
        c["lane_far_m"] = far[-1] if far else math.nan
    eps = [e for e in al.no_steer_episodes(ev) if s["start"] - 0.5 <= e["start"] <= t + 0.5]
    c["no_steer"] = eps[-1] if eps else None
    c["capture"], c["lane_changes"], c["let_go"], c["curve_entry"] = None, [], None, None
    if c["no_steer"]:
        t_go = c["no_steer"]["start"]
        search = [(tt, b) for tt, b in ev if t_go - 2.0 <= tt <= t_go + 0.5 and b.startswith("LCC: searching for a lane")]
        if search:
            t_go = min(t_go, search[-1][0])
        c["let_go"] = t_go
        # The search line's offset (logged first, full precision) and the autopilot line's capture range.
        c["capture"] = al.lcc_capture((search[-1][1] + " " if search else "") + c["no_steer"]["line"])
        c["lane_changes"] = al.lane_file_changes(ev, t_go - dt.TH["lane_swap_before_s"], t_go + dt.TH["lane_swap_after_s"])
        c["curve_entry"] = curve_entry(sig, t_go)
    asked = [(tt, d) for tt, d in logs.planner["decisions"] if t - 20 <= tt <= t and re.match(r"^lane change (left|right) \(route\)", d)]
    c["route_lane_change"] = asked[0] if asked else None
    # The planner's stop in force at t when its state was unknown, and how long the truck had stood.
    held = al.stop_in_force_at(logs.planner.get("stops", []), t)
    c["stop_unknown"] = held if held and held[1]["unknown"] else None
    c["stand_s"] = dt.standing_before(sig, t)
    c["path_mismatch"] = [a for a in anomalies if a["kind"] == "lane_path_mismatch" and a["t0"] <= t and a["t1"] >= t - 2.0]
    c["yard"] = None
    return c


def lead_findings(close):
    """(lead vehicle findings, stop line emergencies) of the lead_gap and acc_emergency findings: an emergency that
    drive.log puts on a stop line ("Speed set by emergency (stop_line)", explain_emergencies) had no vehicle ahead."""
    return [a for a in close if not a.get("stop_line")], [a for a in close if a.get("stop_line")]


def _route_evidence(c):
    """Route facts near a disengagement as words (empty when none)."""
    words = []
    for a, d in c["mismatch"]:
        words.append(f"{a['title']}({_dist(d)})")
    for a in c["route_off"]:
        words.append(a["title"] + f" (provider {al.clock_text(a['t0'])}, 트럭 지남 {al.clock_text(a['t1'])})")
    for a in c["recalc"]:
        words.append(a["title"] + f" {al.clock_text(a['t0'])}")
    return words


def _dist(d):
    return f"{d:.0f} m" if math.isfinite(d) else "거리 모름"


def _lane_end_words(c):
    words = []
    for a, d in c["lane_ends"]:
        words.append(f"{a['title']}({_dist(d)} 앞)")
    for a in c["no_curves"]:
        words.append(a["title"])
    return words


def infer(c):
    """Candidate reasons, most likely first: (reason, confidence high/medium/low, rule id). Every rule
    whose facts are there adds one; the order is the rules' order below."""
    out = []
    reason = c["reason"]
    route = _route_evidence(c)
    ends = _lane_end_words(c)
    div = c["divergence"]
    turn, lane_turn = c["turn_after"], c["lane_turn"]
    if reason == "game_paused":
        out.append(("게임 일시정지(사용자가 메뉴·지도를 엶). 주행 문제 아님", "high", "pause"))
    if reason in ("acc_fault", "error", "relay_release", "node_stopped"):
        out.append((f"소프트웨어 해제: {REASON_KO.get(reason, reason)} {c['detail']}", "high", "software"))
    if reason == "autopilot_start_failed":
        out.append(_start_failed(c))
    if reason == "autopilot_no_lane":
        out.append(_no_lane(c))
    if reason.startswith("yard_"):
        out.append((f"야드 모드가 끝나 넘김: {REASON_KO.get(reason, reason)}" + (f"({c['detail']})" if c["detail"] else ""),
                    "high", "yard"))
    elif c.get("yard") and reason in DRIVER_REASONS:
        out.append((f"야드 모드 중 운전자가 끔({REASON_KO.get(reason, reason)})", "medium", "yard"))
    if c["collision"] or c["contact"]:
        col = (c["collision"] or c["contact"])[0]
        why = f"충돌 {al.clock_text(col['t0'])}: {col['evidence']}"
        before = dict(c, route_off=[a for a in c["route_off"] if a["t0"] <= col["t0"]],
                      recalc=[a for a in c["recalc"] if a["t0"] <= col["t0"]],
                      mismatch=[m for m in c["mismatch"] if m[0]["t0"] <= col["t0"]])
        lead = _route_evidence(before) + ends
        if lead:
            why += "; 그 길로 간 까닭: " + "; ".join(lead[:3])
        if c["reverse_after"] or c["reverse_before"]:
            why += "; 이어서 운전자가 후진"
        out.append((why, "high", "collision"))
    ob = c.get("obstacle")
    if ob is not None and reason in DRIVER_REASONS and not c.get("yard"):
        when = "정지 중" if c["t"] <= ob["t1"] + 0.5 else f"정지가 끝나고 {c['t'] - ob['t1']:.1f} s 뒤"
        passed = ob["ob"].get("passed")
        if passed is not None and c["t"] > ob["t1"] + 0.5:
            when += f"(트럭이 그 자리를 지난 지 {c['t'] - passed:.1f} s 뒤)" if c["t"] >= passed else f"(트럭이 그 자리에 닿기 {passed - c['t']:.1f} s 전)"
        out.append((f"라이다 장애물 {when} 운전자가 넘겨받음({al.clock_text(ob['t0'])}부터: {ob['evidence'].split('; 운전자')[0]}) — 판정: {ob['cause']}",
                    "high" if c["t"] <= ob["t1"] + 0.5 else "medium", "obstacle_stop"))
    held = c.get("stop_unknown")
    if reason in DRIVER_REASONS and held and c.get("stand_s", 0.0) >= 5.0 and not c.get("yard"):
        th, d = held
        what = {"barrier": "차단기", "traffic_light": "신호"}.get(d["kind"], d["kind"])
        out.append((f"planner가 상태를 모르는 {what}({d['key']}) 앞에 세워 둔 채 {c['stand_s']:.0f} s 섬 → 운전자가 넘겨받음"
                    f"(planner {al.clock_text(th)}부터 \"{d['note']}\", 처음 {d['ahead_m']:.0f} m 앞)",
                    "high" if c["stand_s"] >= dt.TH["unknown_stand_s"] else "medium", "stop_unknown"))
    if reason == "lane_end" and c.get("path_mismatch"):
        a = c["path_mismatch"][0]
        out.append((f"drive가 provider와 다른 차로 파일을 따라가다 그 파일 끝에서 섬({al.clock_text(a['t0'])}부터 {a['evidence']}): {a['cause']}",
                    "high", "lane_end_stale"))
    if reason == "lane_end":
        end = c["end_reason"] or ""
        if end in dt.SITE_END_REASONS:
            # The route's end or an entry (P1-16): no dead end. The autopilot parks there (destination_arrived at
            # the route's end, lane_end with the parking brake elsewhere); a lane_end without it is the fifth
            # drive's (drive_speed before P1-16 lost the end reason after the lane's first revision).
            why = {"route_end": "목적지(경로 끝)에서 차로가 끝나 섬", "site_entry": "시설 입구에서 차로가 끝나 섬",
                   "ferry": "페리·열차 입구에서 차로가 끝나 섬"}[end] + f"(provider 끝 이유 {end})"
            if c.get("autopilot") and "parking brake" not in (c["detail"] or ""):
                why += "; 자율주행인데 주차 브레이크 없이 lane_end로 넘김" + ("(도착 처리 destination_arrived가 아님)" if end == "route_end" else "")
        else:
            why = f"차로 파일이 끝나 섬(provider 끝 이유 {end or '모름'})"
        if c["loop"]:
            why += f"; 그 전 {c['loop'][0]['evidence']}"
        if ends:
            why += "; " + "; ".join(ends[:2])
        out.append((why, "high", "lane_end"))
    # The autopilot's own ends (P1-15, P1-16): the detail says what happened.
    if reason == "destination_arrived":
        out.append(("목적지에 서서 주차 브레이크를 걸고 넘김" + (f"({c['detail']})" if c["detail"] else ""), "high", "arrived"))
    driver = reason in DRIVER_REASONS and not c.get("yard")
    if driver and c["reverse_after"] and not c["collision"]:
        rev = c["reverse_after"][0]
        rev_words = f"({al.clock_text(rev['t0'])} {rev['evidence'].split(', 운전자')[0]})"
        lc = ""
        if c["lane_change"]:
            t_lc, side = c["lane_change"][0]
            lc = f"; 해제는 {'왼쪽' if side < 0 else '오른쪽'} 차선 변경 시작 {c['t'] - t_lc:.1f} s 뒤"
        if (route or ends) and c.get("route_lane_change") and c["lane_change"]:
            out.append((f"운전자가 서서 후진{rev_words}: {_route_lane_change_words(c)} — " + "; ".join((route + ends)[:3]),
                        "high", "route_lane_change"))
        elif route or ends:
            out.append((f"운전자가 서서 후진{rev_words}: 트럭이 가려던 길이 아님(차로가 잘못된 길로 감){lc} — " + "; ".join((route + ends)[:3]),
                        "high" if route else "medium", "reverse_after"))
        else:
            why = "운전자가 서서 후진: 그때 차로는 경로를 벗어나지 않았음 — 앞이 막혔거나 회전이 좁아 다시 대려 한 것으로 봄"
            if c["junction_notes"]:
                why += "; drive_speed: " + " / ".join(b[:110] for _, b in c["junction_notes"][-2:])
            if c["recalc_after"]:
                why += f"; 이어서 {c['recalc_after'][0]['title']}"
            out.append((why, "low", "reverse_after"))
    if driver and div and div["kind"] in ("turned", "drifted") and not c["collision"] and not c["lane_change"]:
        side = "왼쪽" if (div["heading_deg"] or 0) > 0 else "오른쪽"
        lane_words = f"차로는 {_turn_words(lane_turn)}, 트럭은 {_turn_words(turn)}" if math.isfinite(turn) else ""
        moved = "벗어나 " + side + "으로 감" if div["kind"] == "turned" else f"{div['max_m']:.1f} m 옆으로 벗어남"
        if route:
            out.append((f"차로가 경로와 갈라짐: 운전자가 차로를 {moved}({lane_words}) — " + "; ".join(route[:3]),
                        "high", "diverged_route"))
        else:
            no_route = ""
            if not c["route"] or c["route"]["unavailable"] or c["route"]["prefabs"] == 0:
                no_route = "; 경로 없음" + (f"(provider: {c['route_error']})" if c.get("route_error") else "") + \
                    " — provider는 기본 규칙(직진·가장 작은 회전)으로 출구를 고름"
            out.append((f"차로가 트럭(운전자)이 가려는 길과 갈라짐: {moved}({div['max_m']:.1f} m, {lane_words}){no_route}"
                        + (f"; {'; '.join(ends[:2])}" if ends else ""), "medium" if not no_route else "high", "diverged"))
    steer = c["onsets"].get("steering")
    straight = math.isfinite(lane_turn) and abs(lane_turn) < 15
    if driver and c["mismatch"] and steer and straight and div and div["kind"] in ("near", "side_lane") and div["max_m"] >= 1.0 \
            and not any(r[2] in ("diverged_route", "collision") for r in out):
        a, d = c["mismatch"][0]
        side = "왼쪽" if c["offset_signed"] > 0 else "오른쪽"
        out.append((f"운전자가 곧은 길에서 {side}으로 {div['max_m']:.1f} m 옮김: 앞 {_dist(d)}의 경로 회전에 따라가는 차로가 갈 수 없음"
                    f"(route_lane_mismatch) — 경로 출구로 가는 차로로 옮기려 한 것으로 봄", "low", "to_route_lane"))
    if driver and steer and math.isfinite(lane_turn) and abs(lane_turn) >= 20 and math.isfinite(turn) and abs(turn) >= 15 \
            and (turn > 0) == (lane_turn > 0) and (not div or div["kind"] == "near") and not c["collision"]:
        why = (f"운전자가 {'좌' if lane_turn > 0 else '우'}회전 곡선을 직접 조향(차로 {lane_turn:+.0f}°, 트럭 {turn:+.0f}°로 같은 쪽, "
               f"차로에서 최대 {_f(div['max_m'] if div else math.nan, 1)} m)")
        if c["driver_throttle_s"] > 2:
            why += f"; 그 전 가속 페달로 {c['driver_throttle_s']:.0f} s 덮어써 {_f(c['speed_before'], 0)} → {_f(c['kmh'], 0)} km/h로 빨라진 채 들어감"
        if c["lat_accel"]:
            why += f"; {c['lat_accel'][0]['title']} {c['lat_accel'][0]['evidence']}"
        out.append((why, "medium" if c["driver_throttle_s"] > 2 else "low", "curve_takeover"))
    if driver and div and div["kind"] == "side_lane" and not c["lane_change"]:
        out.append((f"운전자가 옆 차로로 옮김({div['max_m']:.1f} m)", "medium", "side_lane"))
    if driver and c["lane_change"]:
        t_lc, side = c["lane_change"][0]
        lc_logs = "; ".join(b for _, b in c["lane_change_logs"][-2:])
        out.append((f"차선 변경 중 개입({'왼쪽' if side < 0 else '오른쪽'}, 시작 {c['t'] - t_lc:.1f} s 뒤){'; ' + lc_logs if lc_logs else ''}",
                    "medium", "lane_change"))
    if driver and c["lead"]:
        out.append((f"앞차와 가까움: {c['lead'][0]['title']} {c['lead'][0]['evidence']}", "medium", "lead"))
    if driver and (c["late_stop"] or c["stop_passed"] or c.get("stop_line_emergency")):
        a = (c["late_stop"] or c["stop_passed"] or c["stop_line_emergency"])[0]
        out.append((f"{a['title']}: {a['evidence']}", "medium", "late_stop"))
    if reason in ("cruise_button_off", "cruise_button_reengage") and c["next_start"] and c["next_start"] - c["t"] < 30:
        if math.isfinite(c["next_set_kmh"]) and math.isfinite(c["set_kmh"]) and abs(c["next_set_kmh"] - c["set_kmh"]) >= 8:
            why = f"설정 속도를 바꾸려고 껐다 켬({c['set_kmh']:.0f} → {c['next_set_kmh']:.0f} km/h, {c['next_start'] - c['t']:.0f} s 뒤 다시 켬)"
            if c["driver_throttle_s"] > 2:
                why += f"; 그 전 운전자가 가속 페달로 {c['driver_throttle_s']:.0f} s 덮어씀"
            out.append((why, "medium", "set_speed"))
    if driver and c["driver_throttle_s"] > 3 and math.isfinite(c["limit_kmh"]) and math.isfinite(c["set_now_kmh"]) \
            and c["set_now_kmh"] < c["limit_kmh"] - 10:
        out.append((f"설정 속도({c['set_now_kmh']:.0f} km/h)가 제한({c['limit_kmh']:.0f})보다 낮아 운전자가 가속 페달로 {c['driver_throttle_s']:.0f} s 덮어씀",
                    "low", "slow_set"))
    if driver and c["lcc_error"]:
        out.append((f"차로 추종 오차: {c['lcc_error'][0]['title']} {c['lcc_error'][0]['evidence']}", "medium", "lcc_error"))
    if driver and c["yields"] >= 2 and not any(r[2].startswith("diverged") for r in out):
        out.append((f"그 전 20 s에 LCC가 운전자 조향에 {c['yields']}번 비켜 줌(운전자가 차로 안 위치를 고치려 함)", "low", "yields"))
    if driver and c["overspeed"]:
        out.append((f"{c['overspeed'][0]['title']}: {c['overspeed'][0]['evidence']}", "low", "overspeed"))
    if not out and reason == "pad_button_off":
        inputs = ", ".join(f"{_input_ko(k)} {v['lead_s']:.1f} s 전부터(최대 {v['peak']:+.2f})" for k, v in c["onsets"].items())
        lcc = {0: "꺼짐", 1: "조향 중", 2: "운전자에게 비켜 줌", 3: "차로 찾는 중"}.get(int(c["lcc_state"]) if math.isfinite(c["lcc_state"]) else -1, "모름")
        out.append((f"운전자가 패드 조합으로 끔(LCC {lcc}, 켜진 지 {c['armed_s']:.1f} s" + (f"; {inputs}" if inputs else "") + ")", "low", "pad_off"))
    if not out:
        inputs = ", ".join(f"{_input_ko(k)} {v['lead_s']:.1f} s 전부터(최대 {v['peak']:+.2f})" for k, v in c["onsets"].items())
        out.append((f"원인을 가리지 못함: {REASON_KO.get(reason, reason)}" + (f", {inputs}" if inputs else ""), "low", "unknown"))
    return out


def _route_lane_change_words(c):
    """The planner's route lane change the truck made before a disengagement, as words."""
    t_ask, words = c["route_lane_change"]
    t_lc, side = c["lane_change"][0]
    return (f"planner의 경로 차선 변경({words.split(':')[0]}, {al.clock_text(t_ask)})으로 {'왼쪽' if side < 0 else '오른쪽'} 차로에 "
            f"들어감(해제 {c['t'] - t_lc:.1f} s 전 시작): 그 차로가 경로 출구에 닿지 않음")


def curve_entry(sig, t_go, before_s=3.0):
    """How the truck came into the lane's curve in the before_s seconds up to t_go (LCC letting go): the largest
    speed over the ACC's target (m/s) with that speed and target, the deepest deceleration target (m/s^2) and the
    largest lateral acceleration the lane's curvature asks at the truck's speed (v^2 |curvature|). None without
    the assist topic."""
    if not sig.has("assist"):
        return None
    a, b = sig.window("assist", t_go - before_s, t_go)
    if b - a < 2:
        return None
    tt = sig.t("assist")[a:b]
    v = sig.many("vehicle", "speed", tt, 0.3)
    tgt = sig.f("assist", "target_speed_mps")[a:b]
    over = v - tgt
    if not np.any(np.isfinite(over)):
        return None
    k = int(np.nanargmax(over))
    return {"over_mps": float(over[k]), "v_mps": float(v[k]), "target_mps": float(tgt[k]),
            "accel_min": float(np.nanmin(sig.f("assist", "accel_target_mps2")[a:b])),
            "lat_need": float(np.nanmax(v ** 2 * np.abs(sig.f("assist", "lane_curvature")[a:b])))}


def _start_failed(c):
    """autopilot_start_failed: the truck off the map's lanes, in a yard with no job, the lane file far."""
    why = "자율주행 시작 실패: 지도 차로 밖"
    if c["yard_no_job"]:
        why += "; 야드 안(일 없음: \"Yard: nothing to start ... (no job)\")"
    far = c["lane_far_m"]
    if math.isfinite(far):
        why += (f"; 차로 파일이 트럭에서 {far:.0f} m(다른 곳의 차로)" if far > dt.TH["lane_far_m"]
                else f"; 트럭이 차로 파일에서 {far:.1f} m 벗어남")
    return why + (f" — {c['detail']}" if c["detail"] else ""), "high", "start_failed"


def _capture_words(cap):
    """The truck against LCC's capture range when it let go, as words."""
    if not cap:
        return ""
    parts = []
    if math.isfinite(cap["offset_m"]):
        parts.append(f"옆 {cap['offset_m']:+.2f} m" + (f" > 잡는 범위 {cap['within_m']:.2f} m" if "offset" in cap["outside"] else
                                                     (f"(잡는 범위 {cap['within_m']:.2f} m 안)" if math.isfinite(cap["within_m"]) else "")))
    if math.isfinite(cap["heading_rad"]):
        parts.append(f"방향 {cap['heading_rad']:+.3f} rad" + (f" > 잡는 범위 {cap['within_rad']:.2f} rad" if "heading" in cap["outside"] else
                                                          (f"(잡는 범위 {cap['within_rad']:.2f} rad 안)" if math.isfinite(cap["within_rad"]) else "")))
    return ", ".join(parts)


def _no_lane(c):
    """autopilot_no_lane: LCC let go of the lane (after the lane file changed, when it did), nobody
    steered, the autopilot stopped and handed over; a collision while nobody steered folded in."""
    t_go = c["let_go"] if c["let_go"] is not None else c["t"]
    changes = c["lane_changes"]
    fast = c.get("curve_entry")
    fast = fast if fast and fast["over_mps"] > dt.TH["acc_speed_err_mps"] and fast["lat_need"] > dt.TH["lat_accel_mps2"] else None
    close = any(-3.0 <= tt - t_go <= dt.TH["lane_swap_after_s"] for tt, _, _ in changes)
    speed_words = (f"놓기 전 3 s에 {fast['v_mps']:.1f} m/s, ACC 목표 {fast['target_mps']:.1f} m/s(+{fast['over_mps']:.1f} m/s), 감속 목표는 "
                   f"최소 {fast['accel_min']:.2f} m/s²뿐, 곡선이 요구한 횡가속 {fast['lat_need']:.1f} m/s²") if fast else ""
    if fast and not close:
        why = "곡선에 너무 빠르게 들어가 LCC가 차로를 놓음: " + speed_words
        if changes:
            why += "; 그 전 차로 파일 바뀜: " + "; ".join(f"{al.clock_text(tt)} {LANE_CHANGE_KO[kind]}({tt - t_go:+.1f} s)" for tt, kind, _ in changes[:2])
        conf, rule = "high", "no_lane_fast"
    elif changes:
        why = "차로 파일이 바뀌어 LCC가 놓음: " + "; ".join(
            f"{al.clock_text(tt)} {LANE_CHANGE_KO[kind]}({tt - t_go:+.1f} s, \"{body[:90]}\")" for tt, kind, body in changes[:3])
        conf, rule = ("high" if close else "medium"), "no_lane_swap"
        if fast:
            why += "; 그때 속도도 빠름: " + speed_words
    else:
        why, conf, rule = "LCC가 차로를 놓음(그 앞뒤에 차로 파일 바뀜 없음)", "medium", "no_lane"
    cap = _capture_words(c["capture"])
    if cap:
        why += f"; 놓을 때 {cap}"
    ep = c["no_steer"]
    why += f"; {al.clock_text(t_go)}부터 아무도 조향하지 않음"
    if ep and ep["braking"] is not None:
        why += f", {al.clock_text(ep['braking'])}에 세우기 시작"
    why += ", 서서 주차 브레이크를 걸고 넘김"
    hits = [a for a in c["collision"] + c["contact"] if a["t1"] >= t_go - 0.5]
    if hits:
        why += f"; 조향 없던 중 충돌 {al.clock_text(hits[0]['t0'])}: {hits[0]['evidence'].split(';')[0]}"
    return why, conf, rule


def _turn_words(deg):
    if not math.isfinite(deg):
        return "방향 모름"
    if abs(deg) < 15:
        return f"직진({deg:+.0f}°)"
    return f"{'좌' if deg > 0 else '우'}회전({deg:+.0f}°)"


def _input_ko(k):
    return {"steering": "조향", "brake": "브레이크", "throttle": "가속"}.get(k, k)


def facts_text(c):
    """The context as short Korean lines for the report (a yard session's: yard_text)."""
    if c.get("yard"):
        return yard_text(c["yard"])
    lines = []
    on = c["onsets"]
    if on:
        lines.append("운전자 입력: " + ", ".join(f"{_input_ko(k)} {v['lead_s']:.1f} s 전부터(최대 {v['peak']:+.2f})" for k, v in on.items()))
    lines.append(f"속도 {_f(c['kmh'], 1)} km/h, 설정 {_f(c['set_now_kmh'], 0)} km/h, 제한 {_f(c['limit_kmh'], 0)} km/h, 켜진 시간 {c['armed_s']:.1f} s, "
                 f"LCC 상태 {_f(c['lcc_state'], 0)}, 그 전 10 s 최대 옆 오프셋 {_f(c['offset_max'], 2)} m")
    lines.append(f"차로 남음 {_f(c['remaining'], 0)} m(10 s 최소 {_f(c['remaining_min'], 0)} m), provider 끝 이유 {c['end_reason'] or '-'}")
    d = c["divergence"]
    if d:
        lines.append(f"해제 앞뒤 트럭과 차로: {d['kind']}, 최대 {_f(d['max_m'], 1)} m, 끝의 방향 차 {_f(d['heading_deg'], 0)}°; "
                     f"차로 앞 60 m {_turn_words(c['lane_turn'])}, 트럭 {_turn_words(c['turn_after'])}")
    if c["route"]:
        r = c["route"]
        lines.append(f"경로: revision {r['revision']}, prefab {r['prefabs']}" + (f", {r['unavailable']}" if r["unavailable"] else ""))
    else:
        lines.append("경로: 없음")
    for w in _route_evidence(c) + _lane_end_words(c):
        lines.append("· " + w)
    if c["stops"]:
        lines.append("정지 지점: " + ", ".join(f"{dt.STOP_REASONS.get(e['value'][0])} {e['value'][1]}:{e['value'][2]}"
                                           f"({al.clock_text(e['start'])}–{al.clock_text(e['end'])})" for e in c["stops"][:3]))
    if c["decision"]:
        lines.append(f"판단: \"{c['decision'][:120]}\"")
    if c["next_start"]:
        lines.append(f"다시 켬: {al.clock_text(c['next_start'])}({c['next_start'] - c['t']:.0f} s 뒤), 설정 {_f(c['next_set_kmh'], 0)} km/h")
    return lines


def _f(v, digits):
    return "-" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.{digits}f}"


def disengagements(sig, logs, anomalies, sessions_=None, dropped=()):
    """An anomaly per disengagement (kind "disengage", severity 1) with the most likely reason, plus the
    contexts (for the report). sessions_: the sessions to use (default: all of the logs); dropped: the
    road findings left out inside yard sessions (for their summary)."""
    ss = sessions(sig, logs) if sessions_ is None else sessions_
    out, contexts = [], []
    for s in ss:
        if s["end"] is None:
            continue
        c = context(sig, logs, s, anomalies, ss)
        if s.get("yard"):
            c["yard"] = yard_summary(sig, logs, s, anomalies, dropped)
        cands = infer(c)
        c["candidates"] = cands
        contexts.append(c)
        main, conf, rule = cands[0]
        others = "; ".join(f"{w}({CONFIDENCE_KO.get(cf, cf)})" for w, cf, _ in cands[1:3])
        logs_near = logs.lines(c["t"] - 20, c["t"] + 1, ("drive",), r"^(?!speed=)", 6) + \
            logs.lines(c["t"] - 60, c["t"] + 1, ("follow",), r"^(end |route:|prefab .*crossed|prefab .*route ahead)", 3)
        sev = 1 if s["reason"] != "game_paused" else 4
        ev = f"{REASON_KO.get(s['reason'], s['reason'])}{' (' + s['detail'] + ')' if s['detail'] else ''}, {_f(s['kmh'], 1)} km/h, " \
             f"켜진 지 {c['armed_s']:.1f} s; " + " / ".join(facts_text(c)[:2])
        out.append(dt.anomaly("disengage", sev, s["end"] - 3.0, s["end"], f"해제: {REASON_KO.get(s['reason'], s['reason'])}",
                              ev, main + (f" | 다른 가능성: {others}" if others else ""), conf, logs=logs_near,
                              score=10.0 if rule in ("collision",) else 5.0, group="disengage"))
    return out, contexts, ss


# ---- yard sessions ---------------------------------------------------------------------------------

YARD_SAFETY = ("collision", "damage", "emergency_brake", "contact", "near", "hard_decel", "hitch", "blocked", "lateral_accel")


def yard_summary(sig, logs, s, anomalies=(), dropped=()):
    """One yard-mode session: task, yard, target spot, plan, duration, distance, reversing, the final error to
    the spot, the outcome, the safety findings inside it and the road findings left out. From drive.log's
    yard lines, /ets2/planning/yard_status and /ets2/game/events, whichever has them."""
    t0 = s["start"]
    t1 = s["end"] if s["end"] is not None else sig.end
    y = al.yard_log(logs.drive["events"], t0, t1)
    out = {"start": t0, "end": t1, "duration_s": t1 - t0, "reason": s["reason"], "detail": s["detail"], "task": y["task"],
           "plans": y["plans"], "check": y["check"], "ended": y["ended"], "lines": y["lines"], "yard": "", "target": "",
           "distance_m": math.nan, "reverse_s": 0.0, "reverse_m": math.nan, "reverse_kmh": math.nan, "park_dist_m": math.nan,
           "park_yaw_deg": math.nan, "end_lat_m": math.nan, "end_long_m": math.nan, "end_yaw_rad": math.nan,
           "delivered": None}
    if sig.has("yard"):
        a, b = sig.window("yard", t0 - 0.5, t1 + 1.5)
        for k in range(a, b):
            if not out["task"] or out["task"] == "none":
                out["task"] = str(sig.f("yard", "task")[k])
            for key in ("yard", "target"):
                v = str(sig.f("yard", key)[k])
                if v:
                    out[key] = v
            for key in ("park_dist_m", "park_yaw_deg", "end_lat_m", "end_long_m", "end_yaw_rad"):
                v = float(sig.f("yard", key)[k])
                if math.isfinite(v):
                    out[key] = v
    if sig.has("pose"):
        a, b = sig.window("pose", t0, t1)
        if b - a > 1:
            out["distance_m"] = float(al.path_length(sig.f("pose", "x")[a:b], sig.f("pose", "y")[a:b])[-1])
    if sig.has("vehicle"):
        a, b = sig.window("vehicle", t0, t1)
        tt, v = sig.t("vehicle")[a:b], np.nan_to_num(sig.f("vehicle", "speed")[a:b])
        rr = al.runs(v < -0.3, tt, 0.0, 0.3)
        out["reverse_s"] = float(sum(tt[j] - tt[i] for i, j in rr))
        if rr:
            out["reverse_kmh"] = float(-np.min(v) * 3.6)
            if sig.has("pose"):
                dist = 0.0
                for i, j in rr:
                    p0, p1 = sig.window("pose", tt[i], tt[j])
                    if p1 - p0 > 1:
                        dist += float(al.path_length(sig.f("pose", "x")[p0:p1], sig.f("pose", "y")[p0:p1])[-1])
                out["reverse_m"] = dist
    if sig.has("game_event"):
        a, b = sig.window("game_event", t0, t1 + 15.0)
        for k in range(a, b):
            if str(sig.f("game_event", "id")[k]) == "job.delivered":
                try:
                    out["delivered"] = (float(sig.t("game_event")[k]), json.loads(str(sig.f("game_event", "attributes")[k])))
                except ValueError:
                    out["delivered"] = (float(sig.t("game_event")[k]), {})
    out["safety"] = [a for a in anomalies if a["kind"] in YARD_SAFETY and a["t1"] >= t0 and a["t0"] <= t1]
    out["left_out"] = dict(collections.Counter(a["kind"] for a in dropped if a["t1"] >= t0 - 3 and a["t0"] <= t1 + 3))
    return out


def yard_text(y):
    """A yard session as short Korean lines."""
    lines = []
    kinds = [y["task"]] if y["task"] else []
    for p in y["plans"]:
        if p["kind"] not in kinds:
            kinds.append(p["kind"])
    plans = ", ".join(f"{p['kind']} {p['label']} {p['length_m']:.1f} m·방향 바꿈 {p['cusps']}번" for p in y["plans"][-3:])
    lines.append(f"야드 작업 {' → '.join(kinds) or '-'}" + (f": {y['yard']}" if y["yard"] else "")
                 + (f"; 계획 {len(y['plans'])}개({plans})" if plans else ""))
    lines.append(f"{al.clock_text(y['start'])}–{al.clock_text(y['end'])} {y['duration_s']:.0f} s, 거리 {_f(y['distance_m'], 1)} m, "
                 f"후진 {y['reverse_s']:.0f} s" + (f"({_f(y['reverse_m'], 1)} m, 최대 {_f(y['reverse_kmh'], 1)} km/h)" if y["reverse_s"] > 0 else ""))
    err = []
    if math.isfinite(y["park_dist_m"]):
        err.append(f"자리까지 {y['park_dist_m']:.2f} m·{_f(y['park_yaw_deg'], 1)}°(yard_status)")
    if math.isfinite(y["end_lat_m"]):
        err.append(f"계획 끝에서 옆 {y['end_lat_m']:+.2f} m·앞뒤 {y['end_long_m']:+.2f} m·방향 {math.degrees(y['end_yaw_rad']):+.1f}°")
    if y["check"]:
        err.append(f"drive.log: \"{y['check'][:110]}\"")
    if err:
        lines.append("마지막 위치: " + "; ".join(err))
    outcome = f"{REASON_KO.get(y['reason'], y['reason']) or '켜진 채 기록 끝'}" + (f"({y['detail']})" if y["detail"] else "")
    if y["delivered"]:
        tdl, attr = y["delivered"]
        outcome += (f"; 게임 job.delivered {al.clock_text(tdl)}"
                    + (f"(화물 손상 {100 * attr['cargo.damage']:.1f}%)" if isinstance(attr.get("cargo.damage"), (int, float)) else ""))
    lines.append("결과: " + outcome)
    if y["safety"]:
        lines.append("야드 안 안전 항목: " + "; ".join(f"{a['title']} {al.clock_text(a['t0'])}" for a in y["safety"][:4]))
    if y["left_out"]:
        lines.append("뺀 도로 주행 검사: " + ", ".join(f"`{k}` {n}" for k, n in sorted(y["left_out"].items())))
    return lines
