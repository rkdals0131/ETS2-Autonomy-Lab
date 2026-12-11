"""Toll plazas the truck passed, as raw facts for checking which booths open for the player's truck:
per pass, the booths the provider listed (follow.log "toll plaza" line: semaphore, type, trucks,
entry lanes, taken by the walker, usable), its booth lane change notes ("toll booth:" lines), the
game's toll barriers near the truck's track (/ets2/ground_truth/semaphores: number, type, closest
distance and the state over time), the payment presses (/ets2/drive/command activate_presses, the
planner's /ets2/planning/activate) and the game's player.tollgate.paid and player.fined events. No
verdict: what opened for the truck is read from these rows.

A plaza is a prefab with a toll barrier in the game's semaphores (type 5 BarrierManualTimed, 10
BarrierAutomatic; recordings before audit cache 8 have no types: every barrier) or one follow.log
names as a toll plaza. A pass is a time the truck's GT position came within near_m of one of its
barriers (passes 30 s apart are two).
"""
import json
import math
import re

import numpy as np

import audit_lib as al

TOLL_TYPES = {5: "BarrierManualTimed", 10: "BarrierAutomatic"}
BARRIER_KIND = 2
STATES = {0: "닫히는 중", 1: "닫힘", 2: "열리는 중", 3: "열림", 4: "모름"}
_PLAZA = re.compile(r"^prefab (\S+) ([0-9a-f]+): toll plaza, lane (\d+), booths ?(.*)$")
_NOTE = re.compile(r"^prefab (\S+) ([0-9a-f]+): toll booth: (.*)$")


def _barriers(sig):
    """Every toll barrier entry seen: {(prefab uid, number, x, y): type name}."""
    d = sig.d
    if "semaphores/off" not in d:
        return {}
    uid, num, kind = d["semaphores/prefab_uid"], d["semaphores/number"], d["semaphores/kind"]
    x, y = d["semaphores/x"], d["semaphores/y"]
    tr = d.get("semaphores/type_raw")
    out = {}
    for i in np.flatnonzero(kind == BARRIER_KIND):
        t = tr[i] if tr is not None else math.nan
        typed = math.isfinite(t)
        if typed and int(t) not in TOLL_TYPES:
            continue
        key = (int(uid[i]), int(num[i]), round(float(x[i]), 1), round(float(y[i]), 1))
        out.setdefault(key, TOLL_TYPES.get(int(t), "?") if typed else "?")
    return out


def _passes(tt, dist, near_m, gap_s=30.0):
    inside = np.flatnonzero(dist <= near_m)
    if not len(inside):
        return []
    out, a = [], inside[0]
    for prev, i in zip(inside[:-1], inside[1:]):
        if tt[i] - tt[prev] > gap_s:
            out.append((a, prev))
            a = i
    out.append((a, inside[-1]))
    return [(float(tt[i]), float(tt[j])) for i, j in out]


def _states(sig, key, t0, t1):
    """[(t, state)] of one barrier entry (prefab, number, x, y) on change within [t0, t1]."""
    d = sig.d
    a, b = sig.window("semaphores", t0, t1)
    off, tt = d["semaphores/off"], sig.t("semaphores")
    uid, num, x, y, st = (d[f"semaphores/{f}"] for f in ("prefab_uid", "number", "x", "y", "state"))
    out = []
    for i in range(a, b):
        lo, hi = off[i], off[i + 1]
        hit = np.flatnonzero((uid[lo:hi] == key[0]) & (num[lo:hi] == key[1]) & (np.abs(x[lo:hi] - key[2]) < 0.3)
                             & (np.abs(y[lo:hi] - key[3]) < 0.3))
        if not len(hit):
            continue
        s = int(st[lo + hit[0]])
        if not out or out[-1][1] != s:
            out.append((float(tt[i]), s))
    return out


def plazas(sig, logs, near_m=40.0, track_m=8.0):
    """The toll plaza passes of the drive (module docstring), oldest first."""
    if not sig.has("semaphores") or not sig.has("pose"):
        return []
    follow = (logs.raw or {}).get("follow", []) if logs is not None else []
    lines = [(t, _PLAZA.match(b)) for t, b in follow]
    lines = [(t, m) for t, m in lines if m]
    notes = [(t, _NOTE.match(b)) for t, b in follow]
    notes = [(t, m) for t, m in notes if m]
    barriers = _barriers(sig)
    named = {int(m.group(2), 16) for _, m in lines}
    by_prefab = {}
    for key, kind in barriers.items():
        if kind != "?" or key[0] in named:
            by_prefab.setdefault(key[0], []).append((key, kind))
    pt, px, py = sig.t("pose"), sig.f("pose", "x"), sig.f("pose", "y")
    speed_t, speed = sig.t("vehicle"), sig.f("vehicle", "speed") if sig.has("vehicle") else np.zeros(0)
    out = []
    for uid, entries in by_prefab.items():
        pos = np.array([[k[2], k[3]] for k, _ in entries])
        dist = np.min(np.hypot(px[:, None] - pos[None, :, 0], py[:, None] - pos[None, :, 1]), axis=1)
        for t0, t1 in _passes(pt, dist, near_m):
            a, b = np.searchsorted(pt, t0 - 5), np.searchsorted(pt, t1 + 5, side="right")
            near = []
            for key, kind in entries:
                dd = np.hypot(px[a:b] - key[2], py[a:b] - key[3])
                j = int(np.argmin(dd))
                if dd[j] <= track_m:
                    near.append({"number": key[1], "type": kind, "x": key[2], "y": key[3], "closest_m": round(float(dd[j]), 2),
                                 "closest_t": float(pt[a + j]), "states": _states(sig, key, t0 - 20, t1 + 10)})
            near.sort(key=lambda e: e["closest_m"])
            t_mid = near[0]["closest_t"] if near else 0.5 * (t0 + t1)
            listed = [(t, m) for t, m in lines if int(m.group(2), 16) == uid and t <= t_mid]
            plaza_notes = [(t, m.group(3)) for t, m in notes if int(m.group(2), 16) == uid and t0 - 300 <= t <= t1]
            sa, sb = sig.window("vehicle", t0, t1) if len(speed_t) else (0, 0)
            out.append({
                "prefab": f"{uid:x}", "model": listed[-1][1].group(1) if listed else "", "t0": t0, "t1": t1,
                "booths_line": (listed[-1][0], f"lane {listed[-1][1].group(3)}, booths {listed[-1][1].group(4)}") if listed else None,
                "booth_notes": plaza_notes,
                "near": near,
                "min_speed_kmh": round(float(np.min(speed[sa:sb])) * 3.6, 1) if sb > sa else math.nan,
                "presses": _rows(sig, "command", "activate_presses", t0 - 30, t1 + 10),
                "planner_activate": _rows(sig, "activate", "data", t0 - 30, t1 + 10),
                "events": _events(sig, t0 - 30, t1 + 30),
            })
    out.sort(key=lambda p: p["t0"])
    return out


def _rows(sig, g, field, t0, t1):
    """[(t, value)] of a field within [t0, t1] where it changes, led by its last value before t0."""
    if not sig.has(g) or f"{g}/{field}" not in sig.d:
        return []
    tt, vv = sig.t(g), sig.d[f"{g}/{field}"]
    a, b = sig.window(g, t0, t1)
    out = [(float(tt[a - 1]), float(vv[a - 1]))] if a > 0 else []
    for t, v in zip(tt[a:b], vv[a:b]):
        if not out or out[-1][1] != float(v):
            out.append((float(t), float(v)))
    return out


def _events(sig, t0, t1):
    if not sig.has("game_event"):
        return []
    a, b = sig.window("game_event", t0, t1)
    ids, attrs = sig.d["game_event/id"][a:b], sig.d["game_event/attributes"][a:b]
    return [(float(t), str(i), json.loads(str(x)) if str(x) else {}) for t, i, x in zip(sig.t("game_event")[a:b], ids, attrs)
            if str(i).startswith(("player.tollgate", "player.fined"))]


def markdown(passes):
    """The "요금소" section of summary.md."""
    L = ["## 요금소", ""]
    if not passes:
        return L + ["지난 요금소 없음(GT 신호 목록과 follow.log 기준).", ""]
    L.append("판정 없이 사실만 적습니다. 칸 표기는 provider 줄 그대로 `번호:형식:trucks|small:[진입 차로]:옆 거리[:taken][:usable]`입니다.")
    L.append("")
    for i, p in enumerate(passes, 1):
        L.append(f"### {i}. {al.clock_text(p['t0'])}–{al.clock_text(p['t1'])} prefab {p['prefab']} {p['model']}")
        L.append("")
        if p["booths_line"]:
            L.append(f"- provider 칸({al.clock_text(p['booths_line'][0])}): {p['booths_line'][1]}")
        else:
            L.append("- provider 칸: follow.log에 이 prefab의 toll plaza 줄 없음")
        for t, text in p["booth_notes"]:
            L.append(f"- provider 칸 차선 변경({al.clock_text(t)}): {text}")
        L.append(f"- 구간 최저 속도 {p['min_speed_kmh']} km/h")
        if not p["near"]:
            L.append("- 트럭 자취 8 m 안의 게임 차단기 없음")
        for e in p["near"]:
            states = ", ".join(f"{al.clock_text(t)} {STATES.get(s, s)}" for t, s in e["states"]) or "없음"
            L.append(f"- 게임 차단기 번호 {e['number']} {e['type']} ({e['x']:.1f}, {e['y']:.1f}): 트럭 자취에서 {e['closest_m']} m"
                     f"({al.clock_text(e['closest_t'])}), 상태 {states}")
        if p["presses"]:
            L.append("- activate_presses(/ets2/drive/command): " + ", ".join(f"{al.clock_text(t)} {v:.0f}" for t, v in p["presses"]))
        if p["planner_activate"]:
            L.append("- planner activate: " + ", ".join(f"{al.clock_text(t)} {v:.0f}" for t, v in p["planner_activate"]))
        for t, name, attrs in p["events"]:
            L.append(f"- 게임 event {al.clock_text(t)} {name} {json.dumps(attrs, ensure_ascii=False)}")
        if not p["events"]:
            L.append("- 게임 event(tollgate·fined) 없음")
        L.append("")
    return L
