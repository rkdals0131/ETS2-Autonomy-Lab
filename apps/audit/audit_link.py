"""Findings that join several signals of a recording (apps/audit): the game's damage counters against hard stops
and box overlaps (a collision or a hard braking), the planner's LiDAR obstacle stops with what the driver did and
whether the truck then drove through the obstacle's place, and the game route's revisions (the truck leaving the
route, or the game or the player changing it). Pure: works on audit_detect.Signals, audit_detect.Logs and the
anomalies of the other detectors.
"""
import math

import numpy as np

import audit_lib as al
import audit_detect as dt

TH = dt.TH
DRIVER_REASONS = ("driver_brake", "driver_steering", "driver_takeover", "cruise_button_off", "cruise_button_reengage", "pad_button_off")


# ---- game damage -------------------------------------------------------------------------------------

def wear_known(sig, t0, t1):
    """Whether the recording has the game's wear around [t0, t1] (VehicleStatus with values, core 0.68.0 and newer)."""
    if not sig.has("status") or "status/wear_chassis" not in sig.d:
        return False
    a, b = sig.window("status", t0 - 2.0, t1 + 2.0)
    return b > a and bool(np.any(np.isfinite(sig.f("status", "wear_chassis")[a:b])))


def damage_events(sig):
    """Hits the game counted: groups of rises of the hit-only wears (TH damage_step, damage_gap_s). Dicts t0, t1,
    parts {tractor, trailer, cargo: summed rise}."""
    steps = []
    if sig.has("status") and "status/wear_chassis" in sig.d:
        t = sig.t("status")
        for k in ("wear_cabin", "wear_chassis", "wear_engine", "wear_transmission"):
            steps += [(tt, "tractor", d) for tt, d in al.damage_steps(t, sig.f("status", k, math.nan), TH["damage_step"])]
        steps += [(tt, "cargo", d) for tt, d in al.damage_steps(t, sig.f("status", "job_cargo_damage", math.nan), TH["damage_step"])]
    if sig.has("trailer_wear"):
        t = sig.t("trailer_wear")
        count = sig.f("trailer_wear", "count")
        cargo = not any(k == "cargo" for _, k, _ in steps)
        # Summed over the trailers: a coupled or uncoupled trailer changes the sum without a hit.
        cuts = [0] + [i for i in range(1, len(t)) if count[i] != count[i - 1]] + [len(t)]
        for a, b in zip(cuts[:-1], cuts[1:]):
            steps += [(tt, "trailer", d) for tt, d in al.damage_steps(t[a:b], sig.f("trailer_wear", "wear")[a:b], TH["damage_step"])]
            if cargo:
                steps += [(tt, "cargo", d) for tt, d in al.damage_steps(t[a:b], sig.f("trailer_wear", "cargo_damage")[a:b], TH["damage_step"])]
    out = []
    for g in al.group_times(steps, TH["damage_gap_s"]):
        parts = {}
        for _, k, d in g:
            parts[k] = parts.get(k, 0.0) + d
        out.append({"t0": g[0][0], "t1": g[-1][0], "parts": parts})
    return out


def _damage_words(e):
    names = {"tractor": "트랙터", "trailer": "트레일러", "cargo": "화물"}
    return ", ".join(f"{names[k]} +{100 * v:.3f}%" for k, v in sorted(e["parts"].items()))


def _fines(sig, t0, t1, offence="crash"):
    if not sig.has("game_event"):
        return []
    a, b = sig.window("game_event", t0, t1)
    return [float(sig.t("game_event")[k]) for k in range(a, b)
            if str(sig.f("game_event", "id")[k]) == "player.fined" and f'"fine.offence": "{offence}"' in str(sig.f("game_event", "attributes")[k])]


def hitch_max(sig, t0, t1):
    """The largest hitch angle (deg, tractor heading minus trailer heading, signed) in [t0, t1]; nan without the
    trailer's pose."""
    if not sig.has("trailer") or not sig.has("pose"):
        return math.nan
    tt = np.arange(t0, t1 + 0.25, 0.25)
    yaw = sig.many("pose", "yaw", tt, 0.5)
    hitch = np.degrees(al.angle_diff(yaw, sig.many("trailer", "yaw", tt, 0.5)))
    if not np.any(np.isfinite(hitch)):
        return math.nan
    return float(hitch[int(np.nanargmax(np.abs(hitch)))])


def damage(sig):
    """A finding per hit the game counted (kind damage, severity 1) with the parts, the speed, who drove and the hitch
    angle. The cause is filled by separate_collisions()."""
    out = []
    for e in damage_events(sig):
        v = sig.at("vehicle", "speed", e["t0"], 0.5)
        armed = sig.armed_at(e["t0"])
        fines = _fines(sig, e["t0"] - 3.0, e["t1"] + 3.0)
        e["hitch_deg"] = hitch_max(sig, e["t0"] - 1.0, e["t1"] + 0.5)
        ev = (f"게임 손상 {_damage_words(e)}, {_f(v)} m/s" + ("(후진)" if v < -0.3 else "") + f", {'어시스트 켜짐' if armed else '운전자 주행'}"
              + (f", 꺾임 최대 {e['hitch_deg']:+.0f}°" if math.isfinite(e["hitch_deg"]) and abs(e["hitch_deg"]) >= 20 else "")
              + (f"; 게임 벌금 crash {al.clock_text(fines[0])}" if fines else ""))
        a = dt.anomaly("damage", 1, e["t0"], e["t1"], "게임이 손상을 셈(충돌)", ev, "부딪힘(무엇과는 아래 근거)", "high",
                       score=1000.0 * sum(e["parts"].values()))
        a["damage"] = e
        out.append(a)
    return out


def _f(v, d=1):
    return "-" if v is None or not math.isfinite(v) else f"{v:.{d}f}"


def brake_source(sig, t0, t1, obstacles=()):
    """Who asked for a deceleration in [t0, t1], as words: the planner's obstacle stop, the ACC's emergency mode, the
    planner's stop kind, drive_speed's brake command, the driver's pedal; with the brake values."""
    who = []
    for o in obstacles:
        if o["start"] - 0.5 <= t1 and o["end"] + 1.0 >= t0:
            who.append(f"라이다 장애물 정지({al.clock_text(o['start'])} 시작, 앞범퍼 {o['obstacle_m']:.1f} m 앞, 필요 감속 {_f(o['needs_mps2'])} m/s²)")
            break
    if sig.has("assist"):
        a, b = sig.window("assist", t0 - 1.0, t1)
        if b > a and np.any(sig.f("assist", "acc_mode")[a:b] == 6):
            who.append("ACC 비상 모드")
    stop = sig.at("stop", "reason", t0, 0.5)
    if math.isfinite(stop) and stop > 0 and not (who and stop == 6):
        who.append(f"planner 정지 지점({dt.STOP_REASONS.get(int(stop), int(stop))})")
    cmd = drv = applied = 0.0
    if sig.has("drive"):
        a, b = sig.window("drive", t0 - 0.6, t1)
        if b > a:
            cmd = float(np.nanmax(np.nan_to_num(sig.f("drive", "brake_command")[a:b])))
            drv = float(np.nanmax(np.nan_to_num(sig.f("drive", "brake_manual")[a:b])))
    if sig.has("actuation"):
        a, b = sig.window("actuation", t0 - 0.6, t1 + 0.1)
        if b > a:
            applied = float(np.nanmax(np.nan_to_num(sig.f("actuation", "brake_applied")[a:b])))
    if drv > 0.05:
        who.append(f"운전자 브레이크 {drv:.2f}")
    elif cmd > 0.05 and not who:
        who.append(f"drive_speed 브레이크 명령 {cmd:.2f}")
    return ("; ".join(who) or "누가 냈는지 모름"), f"브레이크 명령 {cmd:.2f}, 적용 {applied:.2f}, 운전자 {drv:.2f}"


def separate_collisions(anomalies, sig, obstacles=(), gaps=None):
    """Joins the game's damage with the hard stops the brake does not explain (collision) and the moving box
    overlaps (contact): one with a hit near it is a collision (high); one without, where the recording has the
    wear, is no collision: a collision becomes emergency_brake (who braked, severity 2 with the assistance on, else
    3), a contact severity 2 (the boxes are estimates). A hit with none of them gets the nearest GT box gap (gaps:
    traffic_contacts' series), a barrier in front, reversing. Changes the anomalies in place; returns them."""
    hits = [a for a in anomalies if a["kind"] == "damage"]
    for a in anomalies:
        if a["kind"] not in ("collision", "contact") or (a["kind"] == "contact" and a["severity"] != 1):
            continue
        near = [h for h in hits if h["t0"] - TH["damage_after_s"] <= a["t1"] and h["t1"] + TH["damage_before_s"] >= a["t0"]]
        if near:
            h = near[0]
            a["confidence"], a["severity"] = "high", 1
            a["evidence"] += f"; 같은 때 게임 손상 {_damage_words(h['damage'])}({al.clock_text(h['t0'])})"
            h.setdefault("linked", []).append(a)
            continue
        if not wear_known(sig, a["t0"], a["t1"]):
            a["evidence"] += "; 게임 손상 자료 없음(VehicleStatus 마모가 기록되지 않음)"
            continue
        if a["kind"] == "contact":
            a["severity"], a["confidence"] = 2, "low"
            a["title"] += ", 게임 손상 없음"
            a["cause"] = "상자 추정(트럭 외곽·교통 상자) 오차이거나 스침: 게임이 손상을 세지 않음"
            continue
        who, brakes = brake_source(sig, a["t0"] - 1.0, a["t1"], obstacles)
        armed = "어시스트 켜짐" in a["evidence"]
        a["kind"] = "emergency_brake"
        a["severity"] = 2 if armed else 3
        a["title"] = "급제동(충돌 아님: 게임 손상 없음)"
        a["evidence"] += f"; {brakes}; 앞뒤 {TH['damage_after_s']:.0f} s에 게임 손상 없음"
        a["cause"] = f"제동: {who}"
        a["confidence"] = "high"
    for h in hits:
        linked = h.get("linked", [])
        if linked:
            k = linked[0]
            h["cause"] = f"{k['title']}({al.clock_text(k['t0'])}): {k['evidence'].split(';')[0]}"
            h["traffic_or_barrier"] = any(x["kind"] == "contact" or "교통" in x.get("cause", "") or "차단기" in x.get("cause", "") for x in linked)
            continue
        words = []
        gap = math.inf
        if gaps is not None and len(gaps[0]):
            i0, i1 = np.searchsorted(gaps[0], h["t0"] - 1.0), np.searchsorted(gaps[0], h["t1"] + 1.0)
            if i1 > i0:
                j = i0 + int(np.argmin(gaps[1][i0:i1]))
                if math.isfinite(gaps[1][j]):
                    gap = float(gaps[1][j])
                    words.append(f"가장 가까운 교통 상자 {gap:.1f} m({int(gaps[2][j]):x})")
        b = dt.barrier_at(sig, h["t0"])
        if b is not None:
            words.append(dt.barrier_words(b))
        v = sig.at("vehicle", "speed", h["t0"], 0.5)
        lat = [x for x in anomalies if x["kind"] == "lateral_accel" and x["t0"] - 1.0 <= h["t1"] and x["t1"] + 1.0 >= h["t0"]]
        if lat:
            words.append(f"같은 때 {lat[0]['title']} {lat[0]['evidence'].split(',')[0]}")
        hitch = h["damage"].get("hitch_deg", math.nan)
        if abs(hitch) >= TH["self_contact_hitch_deg"] and h["damage"]["parts"].get("tractor") and h["damage"]["parts"].get("trailer"):
            what = f"트레일러가 {abs(hitch):.0f}° 꺾여 트랙터와 서로 닿음으로 봄(트랙터·트레일러가 같이 손상)"
        elif v < -0.3:
            what = "후진 중 부딪힘"
        elif gap <= 0.5:
            what = "교통 차량과 부딪힘(상자가 닿았지만 겹침 판정 조건에는 못 미침)"
        else:
            what = "교통 상자와 겹침·브레이크로 설명되지 않는 감속 없이 부딪힘(벽·연석·표지 등 지도 물체로 봄)"
        h["cause"] = what + (": " + "; ".join(words) if words else "")
        h["confidence"] = "high"
        h["traffic_or_barrier"] = gap <= 0.5 or b is not None
    return anomalies


# ---- map objects (research/map_objects) ----------------------------------------------------------------

PLACE_WORDS = {"front_left": "앞 왼쪽 모서리", "front_right": "앞 오른쪽 모서리", "rear_left": "뒤 왼쪽 모서리", "rear_right": "뒤 오른쪽 모서리",
               "front": "앞면", "rear": "뒷면", "left": "왼쪽 옆", "right": "오른쪽 옆"}
KIND_WORDS = {"structure": "prefab 구조물", "curb": "연석·올린 인도", "building": "건물", "wall": "벽", "fence": "울타리", "pole": "기둥·가로등",
              "sign": "표지", "barrier": "방호벽·차단물", "vehicle": "주차된 차량 모델", "vegetation": "식생", "object": "물체"}


def load_map_objects(path):
    """Footprints of research/map_objects/map_objects.py (format ets2-map-objects), or [] without the file."""
    import json
    from pathlib import Path
    p = Path(path) if path else None
    if p is None or not p.exists():
        return []
    doc = json.loads(p.read_text(encoding="utf-8"))
    objs = doc.get("objects", [])
    for o in objs:
        o["outer"] = np.asarray(o["outer"], dtype=float)
        o["holes"] = [np.asarray(h, dtype=float) for h in o.get("holes", [])]
        o["lo"], o["hi"] = o["outer"].min(axis=0), o["outer"].max(axis=0)
    return objs


def rig_map_gaps(boxes, objects, near_m):
    """Each footprint within near_m of one of the rig's boxes: (index, gap, box name, point on the box, box), one
    per box. A footprint holding the box's centre is ground the rig stands on (a raised yard, a misread floor),
    not something it hits: left out for that box."""
    out = []
    lo = np.min([b.min(axis=0) for _, b in boxes], axis=0) - near_m
    hi = np.max([b.max(axis=0) for _, b in boxes], axis=0) + near_m
    for k, o in enumerate(objects):
        if np.any(o["hi"] < lo) or np.any(o["lo"] > hi):
            continue
        for name, b in boxes:
            if al.in_footprint(b.mean(axis=0)[None], o["outer"], o["holes"])[0]:
                continue
            g, pb, _ = al.footprint_gap(b, o["outer"], o["holes"])
            if g <= near_m:
                out.append((k, g, name, pb, b))
    return out


def map_object_causes(anomalies, sig, objects, before_s=1.0, after_s=0.5, step_s=0.1):
    """For each damage the traffic boxes and barriers do not explain: the map object footprint nearest to the
    rig's outline (truck_boxes) between before_s before and after_s after the rise, which box and where on it,
    the gap at the rise, since when the rig already touched it, and a confidence (high: touching, collidable, not
    vegetation, and no other kind as close; medium within map_near_m; low within map_far_m). When the game counted
    damage on the other body too (tractor, or trailer and cargo), the nearest footprint to that body's box is
    added. Adds the words to the damage's cause and stores the candidates under "map_object" and
    "map_object_other". Changes the anomalies in place; returns them."""
    if not objects or not sig.has("pose"):
        return anomalies
    for h in anomalies:
        if h["kind"] != "damage" or h.get("traffic_or_barrier"):
            continue
        t0, t1 = h["t0"], h["t1"]
        z = sig.at("pose", "z", t0, 1.0)
        objs = [o for o in objects if o["kind"] != "overhead_line" and (not math.isfinite(z) or abs(o["floor_z"] - z) <= TH["map_floor_m"])]
        seen = {}
        for t in np.arange(t0 - before_s, t1 + after_s + 1e-9, step_s):
            boxes = _rig_at(sig, t)
            if not boxes:
                continue
            for k, g, name, pb, b in rig_map_gaps(boxes, objs, TH["map_far_m"]):
                old = seen.get((k, name))
                if old is None or g < old["gap"] - 1e-6 or (abs(g - old["gap"]) <= 1e-6 and abs(t - t0) < abs(old["t"] - t0)):
                    seen[(k, name)] = {"index": k, "gap": g, "t": float(t), "box": name, "place": al.box_place(b, pb)}
        if not seen:
            h["cause"] += f"; 지도 물체: {TH['map_far_m']:.1f} m 안에 없음(추출한 지도 물체 기준)"
            continue
        ranked = sorted(seen.values(), key=lambda c: (round(c["gap"] / 0.05), not objs[c["index"]]["collision"],
                                                      objs[c["index"]]["kind"] == "vegetation", abs(c["t"] - t0)))
        c = ranked[0]
        o = objs[c["index"]]
        others = [objs[x["index"]]["kind"] for x in ranked[1:] if objs[x["index"]]["kind"] != o["kind"] and x["gap"] <= c["gap"] + 1.0]
        if c["gap"] <= TH["map_touch_m"] and o["collision"] and o["kind"] != "vegetation" and not others:
            conf = "high"
        elif c["gap"] <= TH["map_near_m"]:
            conf = "medium"
        else:
            conf = "low"
        h["map_object"] = _candidate(sig, t0, o, c, conf)
        words = "지도 물체 후보 " + _candidate_words(o, h["map_object"]) + (f"; 같은 거리 안의 다른 종류: {', '.join(sorted(set(others)))}" if others else "")
        parts = h.get("damage", {}).get("parts", {})
        other_box = "trailer" if c["box"] == "tractor" else "tractor"
        hurt = parts.get("tractor") if other_box == "tractor" else (parts.get("trailer") or parts.get("cargo"))
        alt = [x for x in ranked if x["box"] == other_box]
        if hurt and alt and alt[0]["gap"] <= TH["map_near_m"]:
            oo = objs[alt[0]["index"]]
            h["map_object_other"] = _candidate(sig, t0, oo, alt[0], "medium" if alt[0]["gap"] <= TH["map_touch_m"] else "low")
            words += f"; {'트랙터' if other_box == 'tractor' else '트레일러'}도 손상, 그 외곽에 가장 가까운 것 " + _candidate_words(oo, h["map_object_other"])
        h["cause"] = h["cause"].replace("(벽·연석·표지 등 지도 물체로 봄)", "") + "; " + words
    return anomalies


def _candidate(sig, t0, o, c, conf):
    place, behind = c["place"]
    return {"index": c["index"], "kind": o["kind"], "source": o["source"], "uid": o["uid"], "name": o["name"], "gap_m": c["gap"], "t": c["t"],
            "box": c["box"], "place": place, "behind_front_m": behind, "gap_at_rise_m": _gap_at(sig, t0, o), "confidence": conf,
            "touching_since": _touching_since(sig, t0, o), "t0": t0, "dynamic": bool(o.get("dynamic")), "collision": o["collision"],
            "height_m": o["height_m"]}


def _candidate_words(o, m):
    since = m["touching_since"]
    return (f"{KIND_WORDS.get(o['kind'], o['kind'])}({o['source']} {o['uid']}, {o['name'][:80]}, 높이 {o['height_m'][0]:.1f}–{o['height_m'][1]:.1f} m"
            + ("" if o["collision"] else ", 충돌 꺼짐") + (", 밀리는 물리 물체: 지도 위치는 처음 자리" if o.get("dynamic") else "")
            + f"), 최소 간격 {m['gap_m']:.2f} m({al.clock_text(m['t'])}), "
            + f"{'트랙터' if m['box'] == 'tractor' else '트레일러'} {PLACE_WORDS[m['place']]}(앞에서 {m['behind_front_m']:.1f} m), 손상 때 간격 {_f(m['gap_at_rise_m'], 2)} m"
            + (f", {m['t0'] - since:.1f} s 전부터 닿아 있었음" if since is not None and m["t0"] - since >= 1.0 else "")
            + f", 확신 {({'high': '높음', 'medium': '중간', 'low': '낮음'})[m['confidence']]}")


def _rig_at(sig, t):
    x, y, yaw = sig.at("pose", "x", t, 0.5), sig.at("pose", "y", t, 0.5), sig.at("pose", "yaw", t, 0.5)
    if not all(map(math.isfinite, (x, y, yaw))):
        return []
    front = sig.at("assist", "truck_front_m", t, 1.0)
    tyaw = sig.at("trailer", "yaw", t, 0.5) if sig.has("trailer") else None
    return al.truck_boxes(x, y, yaw, front if front > 0 else al.RIG_FRONT_M, trailer_yaw=tyaw)


def _gap_at(sig, t, o):
    boxes = _rig_at(sig, t)
    return min((al.footprint_gap(b, o["outer"], o["holes"])[0] for _, b in boxes), default=math.nan)


def _touching_since(sig, t0, o, back_s=30.0, step_s=0.25):
    """The first time of the overlap with o that lasts up to t0 (None when the rig does not touch it at t0)."""
    since = None
    for t in np.arange(t0, t0 - back_s, -step_s):
        g = _gap_at(sig, t, o)
        if not (g <= TH["map_touch_m"]):
            break
        since = float(t)
    return since


# ---- LiDAR obstacle stops ------------------------------------------------------------------------------

def _episodes(sig, logs):
    """The planner's obstacle stops: from planner.log's lines, else /ets2/planning/debug, else the stop point's
    reason 6 runs."""
    lines = logs.planner.get("obstacles", [])
    if lines:
        return al.obstacle_episodes(lines, sig.end)
    out = []
    if sig.has("pdebug"):
        t = sig.t("pdebug")
        on = sig.f("pdebug", "ob_stop").astype(bool)
        for i0, i1 in al.runs(on, t, 0.0, 0.3):
            v = sig.at("vehicle", "speed", t[i0], 0.5)
            m = float(sig.f("pdebug", "ob_obstacle_m")[i0])
            acts = bool(np.any(sig.f("pdebug", "ob_acts")[i0:i1 + 1]))
            k = i0 + int(np.argmax(sig.f("pdebug", "ob_acts")[i0:i1 + 1])) if acts else i0
            ended = str(sig.f("pdebug", "ob_ended")[min(i1 + 1, len(t) - 1)])
            out.append({"start": float(t[i0]), "end": float(t[i1]), "ended": ended, "obstacle_m": m, "s": float(sig.f("pdebug", "ob_s0")[i0]),
                        "line_m": m - 3.0, "kmh": v * 3.6, "needs_mps2": al.needed_decel(v, m - 3.0), "acts": acts,
                        "acts_at": float(t[k]) if acts else None, "zone": str(sig.f("pdebug", "ob_zone")[k]),
                        "shown_why": str(sig.f("pdebug", "ob_shown_why")[i0]), "released": []})
        return out
    for e in dt.stop_episodes(sig):
        if e["value"] and e["value"][0] == 6:
            v = sig.at("vehicle", "speed", e["start"], 0.5)
            d = e["s"] - dt.front_s(sig, e["start"])
            out.append({"start": e["start"], "end": e["end"], "ended": "", "obstacle_m": d + 3.0, "s": e["s"], "line_m": d,
                        "kmh": v * 3.6, "needs_mps2": al.needed_decel(v, d), "acts": True, "acts_at": e["start"], "zone": "",
                        "shown_why": "", "released": []})
    return out


def _obstacle_place(sig, e):
    """The obstacle's place: the followed lane's point obstacle_m ahead of the front bumper at the stop's start
    (/ets2/drive/lane), and the grid's unexplained cells within TH obstacle_cell_m of it (the grid the planner had
    then); ((x, y) or None, [(x, y)] cells)."""
    t = e["start"]
    x, y, yaw = sig.pose_at(t, 0.5)
    i = sig.ragged_index("lane", t, 5.0)
    if i is None or not math.isfinite(x) or not math.isfinite(e["obstacle_m"]):
        return None, []
    r = sig.ragged("lane", i, ("x", "y"))
    lane = al.Polyline(np.stack([r["x"], r["y"]], axis=1))
    front = sig.at("assist", "truck_front_m", t, 1.0)
    front = front if front > 0 else al.RIG_FRONT_M
    s, _, _ = lane.project(x + front * math.cos(yaw), y + front * math.sin(yaw))
    if not math.isfinite(s) or s + e["obstacle_m"] > lane.length + 1.0:
        return None, []
    ox, oy = lane.point_at(s + e["obstacle_m"])
    cells = []
    j = sig.ragged_index("obstacle_cells", t + 0.2, 0.5) if sig.has("obstacle_cells") else None
    if j is not None:
        c = sig.ragged("obstacle_cells", j, ("x", "y"))
        cells = [(float(cx), float(cy)) for cx, cy in zip(c["x"], c["y"]) if math.hypot(cx - ox, cy - oy) <= TH["obstacle_cell_m"]]
    return (ox, oy), cells


def _nearest_traffic(sig, t, x, y, points=()):
    """(the nearest GT vehicle's centre distance to (x, y), the smallest distance from the points to a GT vehicle's box);
    nan without the traffic topic then, inf without vehicles."""
    i = sig.ragged_index("traffic", t, 0.5)
    if i is None:
        return math.nan, math.nan
    r = sig.ragged("traffic", i, ("x", "y", "yaw", "length", "width"))
    if not len(r.get("x", [])):
        return math.inf, math.inf
    edge = math.inf
    if points and "length" in r:
        boxes = [("gt", c) for c in al.box_corners(r["x"], r["y"], r["yaw"], r["length"], r["width"])]
        edge = min(al.box_clearance(px, py, boxes)[0] for px, py in points)
    return float(np.min(np.hypot(r["x"] - x, r["y"] - y))), edge


def _passage(sig, e, points):
    """How the truck's body went past the obstacle's points from the stop's start to TH obstacle_follow_s after its
    end: (the first time a point was inside the tractor's or the trailer's box or None, the box, the smallest
    clearance, the first time the truck's position was 2 m past the points' centre or None)."""
    if not points or not sig.has("pose"):
        return None, None, math.inf, None
    a, b = sig.window("pose", e["start"], e["end"] + TH["obstacle_follow_s"])
    pt = sig.t("pose")
    step = max(1, (b - a) // 1500)
    best, through, box, past = math.inf, None, None, None
    cx, cy = np.mean([p[0] for p in points]), np.mean([p[1] for p in points])
    for k in range(a, b, step):
        x, y, yaw = float(sig.f("pose", "x")[k]), float(sig.f("pose", "y")[k]), float(sig.f("pose", "yaw")[k])
        if math.hypot(cx - x, cy - y) > 40:
            continue
        tyaw = sig.at("trailer", "yaw", pt[k], 0.5) if sig.has("trailer") else None
        front = sig.at("assist", "truck_front_m", pt[k], 1.0)
        boxes = al.truck_boxes(x, y, yaw, front if front > 0 else al.RIG_FRONT_M, trailer_yaw=tyaw)
        for px, py in points:
            d, name = al.box_clearance(px, py, boxes)
            if d < best:
                best = d
            if d <= 0.0 and through is None:
                through, box = float(pt[k]), name
        if past is None and (cx - x) * math.cos(yaw) + (cy - y) * math.sin(yaw) < -2.0:
            past = float(pt[k])
        if through is not None and past is not None:
            break
    return through, box, best, past


def _verdict(sig, e, through, box, clearance, past, hits, steered):
    """(verdict, words): false (the body went through the place and the game counted no hit), real (a hit there), around
    (the driver steered past it within obstacle_beside_m), beside (the body passed it within obstacle_beside_m without
    steering: the stop's swept range was wider than where the truck went), not_reached."""
    if through is not None:
        hit = [h for h in hits if h["t0"] - 2.0 <= through <= h["t1"] + 2.0]
        label = {"tractor": "트랙터", "trailer": "트레일러"}.get(box, box)
        if hit:
            return "real", f"실제 물체: {al.clock_text(through)}에 {label}가 그 자리를 지나며 게임 손상 {_damage_words(hit[0]['damage'])}"
        known = wear_known(sig, through, through)
        return "false", (f"오검출: {al.clock_text(through)}에 {label}가 그 자리(격자 칸)를 지나감"
                         + (", 게임 손상 없음" if known else ", 손상 자료 없음(부딪힘 여부 모름)"))
    if past is not None and clearance <= TH["obstacle_beside_m"]:
        if steered:
            return "around", f"운전자가 조향해 {clearance:.1f} m 옆으로 비켜 지나감(실제 물체일 수 있음)"
        return "beside", f"트럭 몸체가 {clearance:.1f} m 옆으로 지나감: 정지 판정 범위 안이었지만 트럭이 실제로 지난 자리 밖"
    if past is not None:
        return "not_reached", f"트럭이 그 자리에서 {clearance:.0f} m 떨어져 지나감(다른 차로·길)"
    return "not_reached", "트럭이 그 자리까지 가지 않음(실제인지 모름)"


def obstacle_stops(anomalies, sig, logs, sessions=()):
    """A finding per planner obstacle stop (kind obstacle_stop) with its evidence (distance, place, the grid's
    unexplained cells there, the nearest GT vehicle, acting or shown only and why, how it ended), what the driver did
    (a takeover, the throttle releasing it, steering) and whether it was real (the truck's body then went through the
    place: a hit or none), with the findings it caused folded in (ACC emergency, late stop, stop line passed, hard
    braking, emergency braking, standing). Severity 2 for an acting stop found false, else 3; 5 for one shown only
    and not found false. Returns (findings, episodes)."""
    eps = _episodes(sig, logs)
    hits = [a for a in anomalies if a["kind"] == "damage"]
    out = []
    ended_driver = [s for s in sessions if s.get("end") is not None and s.get("reason") in DRIVER_REASONS]
    for e in eps:
        place, cells = _obstacle_place(sig, e)
        points = cells or ([place] if place else [])
        through, box, clearance, past = _passage(sig, e, points)
        # The truck got to the place: its body went through it, or past it within obstacle_beside_m.
        passed = through if through is not None else (past if clearance <= TH["obstacle_beside_m"] else None)
        t_hi = max(e["end"], passed or e["end"]) + TH["obstacle_link_s"]
        steer = sig.many("drive", "steering_manual", np.arange(e["start"], max(e["start"] + 0.1, min(t_hi, e["end"] + 10.0)), 0.2), 0.3, 0.0)
        steered = bool(np.any(np.abs(steer) > 0.1))
        verdict, words = _verdict(sig, e, through, box, clearance, past, hits, steered)
        takeovers = [s for s in ended_driver if e["start"] - 0.5 <= s["end"] <= t_hi]
        thr = []
        if sig.has("assist"):
            a0, a1 = sig.window("assist", e["start"], e["end"] + 0.5)
            tt = sig.t("assist")[a0:a1]
            dthr = sig.f("assist", "driver_throttle")[a0:a1].astype(bool)
            thr = [float(tt[i]) for i, _ in al.runs(dthr, tt, 0.0, 0.5)]
        driver = []
        for s in takeovers:
            driver.append(f"{al.clock_text(s['end'])} 해제 {s['reason']}")
        for t in (e["released"] or thr)[:2]:
            driver.append(f"{al.clock_text(t)} 가속 페달" + ("로 풂" if e["released"] else ""))
        if steered:
            driver.append("조향")
        e.update(place=place, cells=len(cells), through=through, passed=passed, link_until=t_hi, verdict=verdict, takeovers=takeovers)
        gt, gt_edge = _nearest_traffic(sig, e["start"], *place, points) if place else (math.nan, math.nan)
        if verdict == "not_reached" and gt_edge <= TH["obstacle_gt_edge_m"]:
            verdict = "vehicle"
            words = (f"격자 칸이 GT 차량 상자에서 {gt_edge:.1f} m 밖: 그 차량(GT 상자보다 크게 잡힌 부분)으로 봄"
                     + ("(트럭은 그 자리에 가지 않음)" if passed is None else ""))
            e["verdict"] = verdict
        linked = []
        for a in anomalies:
            if a["kind"] in ("acc_emergency", "late_stop", "stop_passed", "hard_decel", "emergency_brake", "unexplained_stop", "collision") \
                    and a["t0"] <= e["end"] + 1.0 and a["t1"] >= e["start"] - 0.5 and a.get("obstacle") is None:
                if a["kind"] in ("late_stop", "stop_passed") and "(장애물" not in a["title"]:
                    continue
                if a["kind"] == "acc_emergency" and "obstacle" not in a["cause"] and not a.get("stop_line"):
                    continue
                lead = f"라이다 장애물 정지({al.clock_text(e['start'])}, 앞범퍼 {e['obstacle_m']:.1f} m 앞, 판정 {verdict})"
                if lead not in a["cause"]:
                    a["cause"] = lead + "; " + a["cause"]
                a["obstacle"] = e["start"]
                linked.append(f"{a['title']} {al.clock_text(a['t0'])}")
        if verdict == "real":
            for h in hits:
                if h["t0"] - 2.0 <= through <= h["t1"] + 2.0 and h.get("obstacle") is None:
                    h["cause"] = (f"라이다 장애물 정지({al.clock_text(e['start'])}, 앞범퍼 {e['obstacle_m']:.1f} m 앞)의 자리를 "
                                  f"{al.clock_text(through)}에 지나며 부딪힘; " + h["cause"])
                    h["obstacle"] = e["start"]
                    linked.append(f"{h['title']} {al.clock_text(h['t0'])}")
        how = (f"섬({e['zone']})" if e["zone"] else "섬") if e["acts_at"] is not None else f"표시만({e['shown_why'] or '이유 없음'})"
        ev = (f"앞범퍼 {e['obstacle_m']:.1f} m 앞(s={e['s']:.1f}), 정지선 {e['line_m']:.1f} m, {e['kmh']:.0f} km/h, 필요 감속 {_f(e['needs_mps2'])} m/s²; "
              f"{how}; 격자 미설명 칸 {len(cells)}개" + (f", 가장 가까운 GT 차량 {gt:.0f} m" if math.isfinite(gt) else "")
              + f"; 끝 {al.clock_text(e['end'])}" + (f"({e['ended']})" if e["ended"] else "(기록 끝까지)")
              + (f"; 운전자: {', '.join(driver)}" if driver else "") + (f"; 함께 난 항목: {', '.join(linked[:4])}" if linked else ""))
        acted = e["acts_at"] is not None
        sev = (2 if verdict in ("false", "beside") else 3) if acted else (3 if verdict in ("false", "beside") else 5)
        a = dt.anomaly("obstacle_stop", sev, e["start"], e["end"], "라이다 장애물 정지" + ("" if acted else "(표시만)"), ev, words,
                       "high" if verdict in ("false", "real") else ("medium" if verdict in ("around", "beside", "vehicle") else "low"),
                       logs=[f"planner.log {al.clock_text(e['start'], 3)} {e.get('line', '')[:200]}"] if e.get("line") else [],
                       score=e["end"] - e["start"], x=place[0] if place else math.nan, y=place[1] if place else math.nan)
        a["ob"] = e
        out.append(a)
    return out, eps


def obstacle_at(anomalies, t):
    """The obstacle stop finding in force at t, or whose end or the truck's getting to its place was at most
    TH obstacle_link_s before t, else None."""
    for a in anomalies:
        if a["kind"] == "obstacle_stop" and a["t0"] - 0.5 <= t <= a["ob"]["link_until"]:
            return a
    return None


# ---- the game route's revisions -----------------------------------------------------------------------

def route_changes(sig):
    """The game route's revisions as the recording has them (/ets2/map/route): for each new revision of an
    available route after another available one of the same provider run (the revision went up): dict t, before,
    after (revisions), verdict and words. verdict: destination (the goal moved more than TH goal_moved_m),
    on_route (the truck within TH route_on_m of the previous revision's polyline when it came: the game recalculated
    on the route), departure (farther, after being within it: left_t is the last time within route_on_m, lcc whether
    LCC steered then), approaching (never within it but closer than when the previous revision came: on the way to its
    first node), not_joined (never within it and not closer), unknown (no pose); new_route for the first revision after
    one without a route ("no route": the player set a destination or took a job)."""
    if not sig.has("route"):
        return []
    t = sig.t("route")
    rev = sig.f("route", "revision")
    unav = sig.f("route", "unavailable")
    out = []
    prev = None
    for i in range(len(t)):
        if str(unav[i]):
            continue
        if i > 0 and str(unav[i - 1]) and rev[i] > rev[i - 1]:
            out.append({"t": float(t[i]), "before": int(rev[i - 1]), "after": int(rev[i]), "distance_m": math.nan, "goal_moved_m": math.nan,
                        "left_t": None, "lcc": False, "verdict": "new_route",
                        "words": f"경로가 없다가(\"{unav[i - 1]}\") 새 경로가 생김: 사용자가 목적지를 정하거나 일을 받음, 이탈 아님"})
            prev = i
            continue
        if prev is not None and rev[i] > rev[prev]:
            r0 = sig.ragged("route_line", prev, ("x", "y"))
            line = list(zip(r0["x"], r0["y"]))
            x, y, _ = sig.pose_at(t[i], 2.0)
            d = al.polyline_distance(line, x, y)
            moved = math.hypot(sig.f("route", "goal_x")[i] - sig.f("route", "goal_x")[prev],
                               sig.f("route", "goal_y")[i] - sig.f("route", "goal_y")[prev])
            c = {"t": float(t[i]), "before": int(rev[prev]), "after": int(rev[i]), "distance_m": d, "goal_moved_m": moved,
                 "left_t": None, "lcc": False}
            if moved > TH["goal_moved_m"]:
                c["verdict"], c["words"] = "destination", f"목적지가 바뀜(goal이 {moved:.0f} m 옮겨짐): 사용자나 게임이 경로를 새로 정함, 이탈 아님"
            elif not math.isfinite(d):
                c["verdict"], c["words"] = "unknown", "그때 트럭 위치를 모름"
            elif d <= TH["route_on_m"]:
                c["verdict"], c["words"] = "on_route", f"트럭이 앞 revision 경로에서 {d:.0f} m(경로 위): 게임이 경로 위에서 다시 계산, 이탈 아님"
            else:
                left = _left_route(sig, line, t[prev], t[i])
                c["left_t"] = left
                at = left if left is not None else t[i]
                c["lcc"] = sig.at("assist", "lcc_state", at, 0.5, 0) == 1
                who = "LCC가 조향하던 중" if c["lcc"] else "운전자가 몰던 중"
                if left is not None:
                    c["verdict"] = "departure"
                    c["words"] = (f"트럭이 경로를 벗어나 게임이 다시 계산: {al.clock_text(left)}에 앞 경로에서 {TH['route_on_m']:.0f} m 밖으로 나감"
                                  f"({who}), 새 revision 때 {d:.0f} m")
                elif d < al.polyline_distance(line, *sig.pose_at(t[prev], 2.0)[:2]) - 10.0:
                    # The polyline joins the route's nodes from its first node on, which can be far ahead of the truck.
                    c["verdict"] = "approaching"
                    c["words"] = (f"트럭이 앞 revision 경로의 첫 node 쪽으로 가는 중(새 revision 때 {d:.0f} m, 그 revision이 나올 때보다 가까움)에 "
                                  "게임이 다시 계산: 이탈 아님")
                else:
                    c["verdict"] = "not_joined"
                    c["words"] = (f"트럭이 앞 revision 경로에 {TH['route_on_m']:.0f} m 안으로 들어간 적 없이 게임이 다시 계산"
                                  f"(새 revision 때 {d:.0f} m, {who}): 경로 첫 node로 가지 않고 다른 길로 감")
            out.append(c)
        prev = i
    return out


def _left_route(sig, line, t0, t1, step_s=0.5):
    """The last time in [t0, t1] the truck was within TH route_on_m of the polyline (None when never)."""
    if len(line) < 2 or not sig.has("pose"):
        return None
    poly = al.Polyline(line)
    last = None
    for tq in np.arange(t0, t1, step_s):
        x, y, _ = sig.pose_at(tq, 1.0)
        if not math.isfinite(x):
            continue
        _, lat, inside = poly.project(x, y)
        d = abs(lat) if inside else al.polyline_distance(line, x, y)
        if d <= TH["route_on_m"]:
            last = float(tq)
    return last


def route_revisions(anomalies, sig):
    """Puts the recording's verdict on each route_recalc finding (the follow.log read of the same new revision within
    15 s): route_verdict, its words as the cause; severity 5 when no departure, 2 for a departure while LCC steered,
    3 while the driver drove. A change the provider's log does not have is added. Returns the added findings."""
    changes = route_changes(sig)
    added = []
    recalcs = [a for a in anomalies if a["kind"] == "route_recalc"]
    for c in changes:
        match = [a for a in recalcs if a.get("revision") == c["after"] and abs(a["t0"] - c["t"]) < 15.0]
        if match:
            a = match[0]
        else:
            a = dt.anomaly("route_recalc", 3, c["t"], c["t"], f"게임이 경로를 다시 계산(revision {c['before']} → {c['after']})",
                           f"기록의 /ets2/map/route; goal {c['goal_moved_m']:.0f} m 옮겨짐", "", "medium", score=1.0)
            added.append(a)
        a["route_verdict"] = c["verdict"]
        a["cause"] = c["words"]
        a["confidence"] = "high" if c["verdict"] != "unknown" else "low"
        if a.get("moved"):
            continue
        if c["verdict"] in ("destination", "on_route", "approaching", "new_route"):
            a["severity"] = 5
        elif c["verdict"] in ("departure", "not_joined"):
            a["severity"] = 2 if c["lcc"] else 3
    return added
