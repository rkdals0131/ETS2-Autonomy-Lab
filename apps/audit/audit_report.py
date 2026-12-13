"""The audit's outputs (apps/audit): drive statistics, the ranking, summary.md and anomalies.csv. Pure
(text in, text out); audit.py writes the files.
"""
import collections
import csv
import io
import math
from pathlib import PurePosixPath as Path

import numpy as np

import audit_lib as al
import audit_detect as dt
import audit_disengage as dg

KIND_KO = {
    "disengage": "해제", "collision": "충돌 의심", "blocked": "가속 중 막힘", "contact": "교통 상자 겹침", "near": "교통 상자 근접",
    "reverse": "후진", "hitch": "트레일러 꺾임", "lcc_error": "LCC 오차", "offset_jump": "오프셋 튐", "mpc_fallback": "MPC 폴백",
    "steer_saturation": "조향 포화", "lcc_yield": "LCC 비켜 줌", "lateral_accel": "횡가속", "overspeed": "제한속도 초과",
    "hard_decel": "급감속", "hard_accel": "급가속", "acc_tracking": "ACC 속도 차이", "lead_gap": "앞차 간격", "acc_emergency": "ACC 비상",
    "unexplained_stop": "이유 없는 정지", "lane_end_close": "차로 끝 가까움", "late_stop": "늦은 정지", "light_not_in_game": "게임에 없는 신호",
    "light_state_unknown": "상태 모르는 신호", "stop_passed": "정지선 넘음", "decision_flap": "판단 깜빡임", "decision_state": "판단·어시스트 불일치",
    "lane_change_abort": "차선 변경 중단", "blinker_mismatch": "깜빡이·회전 불일치", "policy_error": "정책 오류", "lane_end": "차로 파일 끝",
    "no_curves": "곡선 없는 prefab", "route_mismatch": "경로 출구에 못 감", "route_off": "경로 아닌 출구", "route_recalc": "경로 다시 계산",
    "lane_lost": "차로 없음", "lane_restart": "차로 재시작", "loop": "고리 돌기", "topic_gap": "토픽 공백", "record_gap": "기록 공백",
    "pause": "일시정지", "state_age": "상태 나이", "relay_counter": "릴레이 카운터", "log_error": "로그 오류", "lane_change_withdrawn": "차선 변경 철회",
    "route_flip": "경로 출구가 바뀜", "teleport": "위치 이동", "lane_end_side": "옆 차로 파일 끝",
    "lane_change_early": "너무 이른 차선 변경", "lane_change_back": "원래 차로로 돌아옴", "lane_change_stuck": "Done에 머묾",
    "lane_search": "LCC 차로 찾기", "lane_end_site": "경로 끝·시설 입구 차로 끝",
    "junction_wait": "교차로 양보 정지", "damage": "게임 손상(충돌)", "emergency_brake": "급제동(충돌 아님)",
    "obstacle_stop": "라이다 장애물 정지", "stop_state_unknown": "상태 모르는 정지 대상에 섬", "lane_path_mismatch": "provider와 다른 차로 파일",
}
MANUAL_INPUT_KO = {"throttle": "가속", "steering": "조향", "brake": "제동"}


def locate(anomalies, sig):
    """Fill x, y of anomalies without a place from the truck's pose at t0."""
    for a in anomalies:
        if not (isinstance(a["x"], float) and math.isfinite(a["x"])):
            x, y, _ = sig.pose_at(a["t0"], 2.0)
            a["x"], a["y"] = x, y
    return anomalies


def rank(anomalies):
    """Severity first (1 collision / disengagement cause .. 4 data, 5 for reference: no anomaly), then score
    (larger first), then time."""
    return sorted(anomalies, key=lambda a: (a["severity"], -a["score"], a["t0"]))


def _road_controls(sig, sessions):
    """Manual inputs and total variation in the automatic portions of each axis."""
    t = sig.t("drive")
    # DriveState alone cannot tell the road and yard modes apart. Use AssistState when there
    # are no session logs, since yard mode publishes both road assists as off.
    road = dt._assist_on(sig, t) if any(s.get("source") == "DriveState" for s in sessions) else np.zeros(len(t), bool)
    for s in sessions:
        if not s.get("yard") and s.get("source") != "DriveState":
            road |= (t >= s["start"]) & (t < (s["end"] if s["end"] is not None else math.inf))
    for start, end in dg.yard_windows(sessions, sig.end):
        road &= ~((t >= start) & (t < end))
    road &= sig.f("drive", "armed", False) > 0.5
    axes = np.nan_to_num(sig.f("drive", "axes", 0)).astype(np.uint8)
    out = {}
    variation = {}
    applied_t = sig.t("actuation")
    # DriveState.axes bit 1 owns steering and bit 2 owns both pedals.
    for name, bit in (("throttle", 2), ("steering", 1), ("brake", 2)):
        values = sig.f("drive", f"{name}_manual", math.nan)
        measured = road & ((axes & bit) != 0) & np.isfinite(values)
        if not measured.any():
            out[name] = None
            continue
        # Measure commands and applied values on their native clocks. Never
        # charge a step across a handover, a pause or missing telemetry.
        automatic = measured & (values == 0) & (sig.f("drive", "active", False) > .5)
        automatic &= sig.many("vehicle", "paused", t, default=0) == 0
        for group, field, times in (("drive", "command", t), ("actuation", "applied", applied_t)):
            signal = sig.f(group, f"{name}_{field}", math.nan)
            active = automatic if group == "drive" else al.last_at_many(t, automatic, times, .5, False)
            active = (active > 0) & np.isfinite(signal)
            step = np.diff(times)
            same = active[1:] & active[:-1] & (step > 0) & (step <= .5)
            seconds = step[same].sum()
            if seconds > 0:
                variation[f"{name}_{field}"] = dict(seconds=float(seconds),
                    tv_per_s=float(np.abs(np.diff(signal)[same]).sum() / seconds))
        out[name] = []
        for span in al.value_runs(measured & (values != 0), t):
            end = span["end"]
            next_sample = span["last"] + 1
            if next_sample < len(t) and measured[next_sample] and t[next_sample] - end <= 0.5:
                end = t[next_sample]
            out[name].append({"start_s": float(span["start"]), "end_s": float(end)})
    return out, variation


def stats(sig, logs, sessions):
    """Distance, time, assisted share, disengagements and manual inputs."""
    out = {"duration_s": sig.end - sig.start}
    if sig.has("pose"):
        pt = sig.t("pose")
        x, y = sig.f("pose", "x"), sig.f("pose", "y")
        dist = al.path_length(x, y)
        out["distance_km"] = float(dist[-1]) / 1000
        # Assisted: inside drive_speed's sessions (drive.log; the relay's DriveState without logs).
        armed = np.zeros(len(pt), dtype=bool)
        for s in sessions:
            armed |= (pt >= s["start"]) & (pt <= (s["end"] if s["end"] is not None else sig.end))
        yard = np.zeros(len(pt), dtype=bool)
        for s in sessions:
            if s.get("yard"):
                yard |= (pt >= s["start"]) & (pt <= (s["end"] if s["end"] is not None else sig.end))
        steps = np.diff(dist)
        out["assisted_km"] = float(steps[armed[1:]].sum()) / 1000
        out["yard_km"] = float(steps[yard[1:]].sum()) / 1000
    else:
        out["distance_km"] = out["assisted_km"] = out["yard_km"] = math.nan
    paused = 0.0
    if sig.has("vehicle"):
        t = sig.t("vehicle")
        p = sig.f("vehicle", "paused")
        paused = float(sum(t[b] - t[a] for a, b in al.runs(p, t)))
    out["paused_s"] = paused
    armed_s = sum(((s["end"] or sig.end) - max(s["start"], sig.start)) for s in sessions)
    out["armed_s"] = armed_s
    driving = out["duration_s"] - paused
    out["armed_share"] = armed_s / driving if driving > 0 else math.nan
    out["assisted_share_distance"] = out["assisted_km"] / out["distance_km"] if out["distance_km"] else math.nan
    ended = [s for s in sessions if s["end"] is not None]
    out["disengagements"] = len(ended)
    out["by_reason"] = dict(collections.Counter(s["reason"] for s in ended))
    out["interventions"] = sum(1 for s in ended if s["reason"] in dg.DRIVER_REASONS)
    out["interventions_per_km"] = out["interventions"] / out["assisted_km"] if out["assisted_km"] else math.nan
    out["disengagements_per_km"] = out["disengagements"] / out["assisted_km"] if out["assisted_km"] else math.nan
    out["manual_overrides"], out["control_variation"] = _road_controls(sig, sessions)
    out["sessions"] = len(sessions)
    out["yard_sessions"] = sum(1 for s in sessions if s.get("yard"))
    return out


def _f(v, d=1):
    return "-" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.{d}f}"


def _md(text):
    return str(text).replace("|", "\\|").replace("\n", " ")


def _conf(code):
    return dg.CONFIDENCE_KO.get(code, code)


def csv_text(anomalies, start):
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["rank", "severity", "severity_name", "kind", "kind_ko", "clock_start", "clock_end", "t_start_s", "duration_s",
                "x", "y", "title", "evidence", "cause", "confidence", "figure", "logs"])
    for i, a in enumerate(anomalies, 1):
        w.writerow([i, a["severity"], dt.SEVERITY[a["severity"]], a["kind"], KIND_KO.get(a["kind"], a["kind"]),
                    al.clock_text(a["t0"]), al.clock_text(a["t1"]), f"{a['t0'] - start:.2f}", f"{a['t1'] - a['t0']:.2f}",
                    _f(a["x"]), _f(a["y"]), a["title"], a["evidence"], a["cause"], _conf(a["confidence"]), a.get("figure", ""),
                    " | ".join(a["logs"])])
    return buf.getvalue()


def raw_md(raw):
    """summary.md lines linking the whole-drive raw material: where/*.png and cameras/*.jpg."""
    L = ["## 어디를 달렸나와 카메라 (사람이 읽는 원시 자료)", ""]
    L.append("판정이나 기준선 없이 신호와 화면만 둡니다(읽는 법: `apps/audit/README.md` \"어디를 달렸나와 카메라\").")
    L.append("")
    if raw.get("where"):
        clocks = [Path(p).stem.split("-")[-1] for p in raw["where"]]
        L.append("- 어디를 달렸나(쪽마다 시작 시각): " + ", ".join(f"[{c[:2]}:{c[2:4]}:{c[4:]}]({p})" for c, p in zip(clocks, raw["where"])))
    if raw.get("cameras"):
        L.append(f"- 카메라 왼쪽 | 앞 | 오른쪽, 프레임 {raw['frames']}개:")
        L.append("")
        L.append("| 장 | 처음 | 끝 | 프레임 |")
        L.append("|---|---|---|---|")
        for p, t0, t1, n in raw["cameras"]:
            L.append(f"| [{Path(p).name}]({p}) | {al.clock_text(t0)} | {al.clock_text(t1)} | {n} |")
    elif raw.get("note"):
        L.append(f"- 카메라: {raw['note']}")
    L.append("")
    return L


def summary_md(name, info, st, ranked, contexts, size_rows, mb_min, file_mb_min, per_kind=6, yards=(), raw=None, tolls=()):
    """summary.md: the drive, the statistics, the whole-drive raw material (raw: where pages, camera sheets),
    the yard-mode sessions, the toll plazas passed (tolls: audit_toll.markdown lines), every disengagement with its estimated reason, the anomalies by severity (each
    kind's first per_kind items, the rest counted), counts per kind, the recording's size per topic."""
    L = [f"# 주행 기록 감사: {name}", ""]
    L.append(f"- 기록: `{info['bag']}`")
    L.append(f"- 로그: `{info['logs'] or '없음'}`" + (f", 재생 판단: `{info['replay']}`" if info.get("replay") else ""))
    L.append(f"- 구간: {al.clock_text(info['start'])} – {al.clock_text(info['end'])} ({st['duration_s']:.0f} s), "
             f"일시정지 {st['paused_s']:.0f} s")
    L.append(f"- 거리 {_f(st['distance_km'], 2)} km, 어시스트가 켜진 거리 {_f(st['assisted_km'], 2)} km "
             f"({_f(100 * st['assisted_share_distance'], 0)}%), 켜진 시간 {st['armed_s']:.0f} s (일시정지 뺀 시간의 {_f(100 * st['armed_share'], 0)}%)")
    reasons = ", ".join(f"{dg.REASON_KO.get(k, k)} {v}" for k, v in sorted(st["by_reason"].items(), key=lambda kv: -kv[1]))
    L.append(f"- 해제 {st['disengagements']}번({reasons}), 그중 운전자 입력·조작으로 해제 {st['interventions']}번. 켜진 1 km당 운전자 해제 "
             f"{_f(st['interventions_per_km'], 2)}, 해제 {_f(st['disengagements_per_km'], 2)}")
    overrides = st.get("manual_overrides", {})
    if overrides:
        counts_text = ", ".join(f"{MANUAL_INPUT_KO[k]} {'자료 없음' if spans is None else str(len(spans)) + '구간'}"
                                for k, spans in overrides.items())
        L.append(f"- 도로 보조 중 운전자 입력 {counts_text}. 한 상황에서 여러 입력 구간이 생길 수 있습니다.")
    variation = st.get("control_variation", {})
    for field, what in (("command", "제어기 명령"), ("applied", "게임 적용값")):
        values = [f"{name_ko} {variation[key]['tv_per_s']:.3f}" for name, name_ko in MANUAL_INPUT_KO.items()
                  if (key := f"{name}_{field}") in variation]
        if values:
            L.append(f"- 수동 입력이 없는 도로 보조 중 {what}의 초당 총변동은 " + ", ".join(values) + "입니다.")
    rules = collections.Counter(c["candidates"][0][2] for c in contexts)
    if rules:
        L.append("- 해제의 추정 원인 규칙: " + ", ".join(f"`{k}` {v}" for k, v in sorted(rules.items(), key=lambda kv: (-kv[1], kv[0]))))
    counts = collections.Counter(a["severity"] for a in ranked)
    anomalous = [k for k in sorted(dt.SEVERITY) if k <= 4]
    L.append(f"- 찾은 이상 {sum(counts.get(k, 0) for k in anomalous)}개: " + ", ".join(f"{dt.SEVERITY[k]} {counts.get(k, 0)}" for k in anomalous)
             + (f"; 참고(이상 아님) {counts[5]}개" if counts.get(5) else ""))
    if st.get("outside_disengagements") or st.get("outside_anomalies"):
        L.append(f"- 이 기록 구간 밖의 해제 {st.get('outside_disengagements', 0)}번과 로그 항목 {st.get('outside_anomalies', 0)}개는 뺐습니다"
                 "(같은 로그 폴더의 다른 기록 것)")
    if st.get("yard_sessions"):
        L.append(f"- 야드 모드 {st['yard_sessions']}번(거리 {_f(st.get('yard_km', math.nan) * 1000, 0)} m): 그 안에서는 도로 주행 검사 "
                 f"{st.get('yard_left_out', 0)}개를 빼고 충돌·안전 검사만 둠(아래 \"야드 모드\")")
    L.append(f"- 기준값과 탐지 방법은 `apps/audit/README.md`, 전체 목록은 `anomalies.csv`입니다.")
    L.append("")
    spans = sorted((span["start_s"], span["end_s"], MANUAL_INPUT_KO[k])
                   for k, items in overrides.items() for span in items or [])
    if spans:
        L += ["## 도로 보조 중 운전자 입력", "", "| 입력 | 시작 | 종료 | 지속 시간 |", "|---|---|---|---|"]
        for start, end, name in spans:
            L.append(f"| {name} | {al.clock_text(start, 3)} | {al.clock_text(end, 3)} | {end - start:.2f} s |")
        L.append("")
    if raw:
        L += raw_md(raw)
    if yards:
        L.append("## 야드 모드")
        L.append("")
        for i, y in enumerate(yards, 1):
            L.append(f"### 야드 {i}. {al.clock_text(y['start'])} {y['task'] or '-'}")
            L.append("")
            for line in dg.yard_text(y):
                L.append(f"- {_md(line)}")
            L.append("")
    L += list(tolls)
    L.append("## 해제마다 추정 원인")
    L.append("")
    if not contexts:
        L.append("해제 없음.")
    for i, c in enumerate(contexts, 1):
        main, conf, rule = c["candidates"][0]
        L.append(f"### {i}. {al.clock_text(c['t'])} {dg.REASON_KO.get(c['reason'], c['reason'])}"
                 + (f" ({c['detail']})" if c["detail"] else "") + f", {_f(c['kmh'], 1)} km/h")
        L.append("")
        L.append(f"- **추정 원인({_conf(conf)})**: {main}")
        for w, cf, _ in c["candidates"][1:4]:
            L.append(f"- 다른 가능성({_conf(cf)}): {w}")
        for line in dg.facts_text(c):
            L.append(f"- {line}")
        fig = c.get("figure")
        if fig:
            L.append(f"- 그림: [{fig}]({fig})")
        a = c.get("anomaly")
        if a and a["logs"]:
            L.append("- 로그:")
            for line in a["logs"]:
                L.append(f"  - `{_md(line)}`")
        L.append("")
    L.append("## 심각도 순 목록")
    L.append("")
    L.append("같은 종류는 근거 크기 순으로 앞의 몇 개만 적고 나머지는 개수만 적습니다(전부는 `anomalies.csv`).")
    L.append("")
    for sev in sorted(dt.SEVERITY):
        items = [a for a in ranked if a["severity"] == sev and a["kind"] != "disengage"]
        if sev == 1:
            items = [a for a in ranked if a["severity"] == sev]
        if not items:
            continue
        L.append(f"### {sev}. {dt.SEVERITY[sev]} ({len(items)}개)")
        L.append("")
        by_kind = collections.OrderedDict()
        for a in items:
            by_kind.setdefault(a["kind"], []).append(a)
        for kind, rows in by_kind.items():
            L.append(f"**{KIND_KO.get(kind, kind)}** ({len(rows)}개)")
            L.append("")
            for a in rows[:per_kind]:
                where = f"({_f(a['x'], 0)}, {_f(a['y'], 0)})"
                span = al.clock_text(a["t0"]) + (f"–{al.clock_text(a['t1'])}" if a["t1"] - a["t0"] >= 0.5 else "")
                L.append(f"- {span} {where} **{_md(a['title'])}** — {_md(a['evidence'])}")
                if a["cause"]:
                    L.append(f"  - 추정 원인({_conf(a['confidence']) or '-'}): {_md(a['cause'])}")
                for line in a["logs"][:3]:
                    L.append(f"  - `{_md(line)}`")
                if a.get("figure"):
                    L.append(f"  - 그림: [{a['figure']}]({a['figure']})")
            if len(rows) > per_kind:
                L.append(f"- 외 {len(rows) - per_kind}개")
            L.append("")
    L.append("## 종류별 개수")
    L.append("")
    L.append("| 심각도 | 종류 | 개수 |")
    L.append("|---|---|---|")
    kc = collections.Counter((a["severity"], a["kind"]) for a in ranked)
    for (sev, kind), n in sorted(kc.items()):
        L.append(f"| {dt.SEVERITY[sev]} | {KIND_KO.get(kind, kind)} | {n} |")
    L.append("")
    L.append("## 기록 크기")
    L.append("")
    L.append(f"- 메시지 바이트 합 1분에 {mb_min:.1f} MB, 파일 1분에 {file_mb_min:.1f} MB"
             + (f" (청크 압축 {', '.join(info['chunks']['compression'])}, 압축 뒤 {info['chunks']['compressed_bytes'] / 1e6:.0f} MB / 압축 전 "
                f"{info['chunks']['uncompressed_bytes'] / 1e6:.0f} MB)" if info.get("chunks") else ""))
    if info.get("traffic_entries_mean"):
        L.append(f"- 교통 GT 메시지 하나에 상자 평균 {info['traffic_entries_mean']:.0f}개(최대 {info['traffic_entries_max']})")
    L.append("")
    L.append("| 토픽 | 형식 | 개수 | 주기 Hz | 메시지당 바이트 | MB(압축 전) | 비율 |")
    L.append("|---|---|---|---|---|---|---|")
    for r in size_rows:
        L.append(f"| `{r['topic']}` | {r['type']} | {r['count']} | {r['hz']:.1f} | {r['bytes_per_msg']:.0f} | {r['mb']:.1f} | {100 * r['share']:.1f}% |")
    L.append("")
    return "\n".join(L) + "\n"
