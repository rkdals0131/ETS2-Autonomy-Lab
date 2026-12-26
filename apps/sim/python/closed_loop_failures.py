"""Where and why a trajectory policy's closed loop runs fail (README "닫힌 고리 평가").

  closed_loop_failures.py events --out <eval dir> --policy <name> [--teacher teacher] [--json <file>] [--md <file>]
  closed_loop_failures.py trace  --out <eval dir> --run <base>__<policy> [--from <t>] [--to <t>]

events: every run of the policy that did not finish (closed_loop.py's rule) and every red light
crossing, each with the place (time, distance driven, the ego's lane, the nearest lane on the route,
the junction ahead), the scenes the policy saw before it (policy_scenes.jsonl.gz: the planner's lane
change state, the offset from the route line, the policy's trajectory at 2, 4 and 8 s against the route
line, the stop and the light in force) and the teacher at the same place of the paired run
<base>__<teacher> (its episode, samples.jsonl and decisions.jsonl). A first cause per event from the
rules in classify(); the evidence is in the event so a reader can overrule it.
trace: one line per scene of a run (the same columns), for reading a failure by hand.

The scene's "route" is the planner's followed lane from -20 to +120 m (sim_city sample_scene), not the
whole GPS route; lanes say on_route when the next route exit is reachable without a lane change.
"""
from __future__ import annotations

import argparse
import collections
import gzip
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "apps/learn"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from closed_loop import finished, recorded_names, DEADLOCK  # noqa: E402
from traj import scene as S  # noqa: E402
from traj import scorer as SC  # noqa: E402
from sim_world import dynamics as MP  # noqa: E402

LEFT_STRIP_AFTER_S = 5.0          # sim_city ends left_strip 5 s after the truck left the strip's lanes
ON_LANE_M = 1.75                  # within this of a lane's centreline the truck is in it
WINDOW_S = 12.0
TEACHER_PATH_M = 2.5              # farther than this from the teacher's driven path: not where the teacher drove


def read_jsonl(path):
    path = Path(path)
    if not path.exists() and Path(str(path) + ".gz").exists():
        path = Path(str(path) + ".gz")
    if not path.exists():
        return []
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def route_kind(base):
    return "own" if "-own-" in base else "turn" if re.search(r"-t\d+n\d+-", base) else "other"


class Run:
    def __init__(self, folder):
        self.dir = Path(folder)
        self.name = self.dir.name
        self.metrics = json.loads((self.dir / "metrics.json").read_text(encoding="utf-8"))
        self.rows = read_jsonl(self.dir / "episode.jsonl")
        self.t = np.array([r["t"] for r in self.rows]) if self.rows else np.zeros(0)
        xy = np.array([r["ego"][:2] for r in self.rows]) if self.rows else np.zeros((0, 2))
        self.xy = xy
        self.dist = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]) if len(xy) else np.zeros(0)
        self.decisions = read_jsonl(self.dir / "decisions.jsonl")
        self.neural = read_jsonl(recorded_names.result(self.dir))
        self._scenes = None

    def neural_between(self, t0, t1):
        return [d for d in self.neural if t0 - 1e-6 <= float(d.get("t", -1)) <= t1 + 1e-6]

    @property
    def scenes(self):
        """[(t, scene, answer or None)]: the policy's dump, or the run's samples.jsonl (the teacher)."""
        if self._scenes is None:
            dump = read_jsonl(self.dir / "policy_scenes.jsonl.gz")
            if dump:
                self._scenes = [(float(d["scene"]["t"]), d["scene"], d.get("answer")) for d in dump]
            else:
                self._scenes = [(float(d["t"]), d, None) for d in read_jsonl(self.dir / "samples.jsonl")]
        return self._scenes

    def row_at(self, t):
        return int(np.clip(np.searchsorted(self.t, t - 1e-6), 0, len(self.t) - 1))

    def scene_at(self, t):
        sc = self.scenes
        if not sc:
            return None
        i = int(np.argmin([abs(s[0] - t) for s in sc]))
        return sc[i]

    def scenes_between(self, t0, t1):
        return [s for s in self.scenes if t0 - 1e-6 <= s[0] <= t1 + 1e-6]

    def events(self, kinds, t0, t1):
        return [d for d in self.decisions if d.get("event") in kinds and t0 <= d.get("t", -1) <= t1]


def _poly_near(pts, p=(0.0, 0.0)):
    """Distance from p to the polyline pts and p's signed lateral offset from it (left +)."""
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    if len(pts) == 0:
        return math.inf, 0.0
    if len(pts) == 1:
        return float(np.hypot(*(pts[0] - p))), 0.0
    _, lat, _ = S.route_project(np.asarray([p], dtype=np.float64), pts)
    a, b = pts[:-1], pts[1:]
    ab = b - a
    u = np.clip(((np.asarray(p) - a) * ab).sum(1) / np.maximum((ab ** 2).sum(1), 1e-12), 0, 1)
    d = np.hypot(*(a + u[:, None] * ab - np.asarray(p)).T)
    return float(d.min()), float(lat[0])


def features(scene, answer=None):
    """The columns of one scene (and the policy's answer) that the failure rules read."""
    ego = scene.get("ego") or {}
    route = np.asarray(scene.get("route") or [], dtype=np.float64).reshape(-1, 2)
    f = {"t": float(scene.get("t", 0.0)), "v": float(ego.get("v", 0.0)), "lever": int(ego.get("lever", 0) or 0)}
    lc = ego.get("lane_change") or {}
    f["lc"] = f"{lc.get('state', 'none')}{'' if not lc.get('side') else '+' if lc.get('side') > 0 else '-'}"
    f["want_side"] = int((scene.get("teacher") or {}).get("want_side", 0) or 0)
    f["decision"] = str(scene.get("decision") or "")
    stop = scene.get("stop") or {}
    f["stop"] = [int(stop.get("reason", 0)), float(stop.get("distance_m", -1.0))]
    lights = sorted(scene.get("lights") or [], key=lambda l: l[0])
    f["light"] = lights[0][:3] if lights else None
    goal = scene.get("goal")
    f["goal_m"] = float(goal["d_m"]) if isinstance(goal, dict) else None
    js = sorted(scene.get("junctions") or [], key=lambda j: j.get("d_m", 1e9))
    f["junction"] = [js[0].get("d_m"), js[0].get("turn")] if js else None
    if len(route) >= 2:
        s, lat, head = S.route_project(np.zeros((1, 2)), route)
        f["off"] = float(lat[0])
        f["head"] = float(S.wrap(-head[0]))
        f["route_ahead_m"] = float(np.sum(np.hypot(*np.diff(route, axis=0).T)) - s[0])
    else:
        f["off"], f["head"], f["route_ahead_m"] = 0.0, 0.0, 0.0
    lanes = scene.get("lanes") or []
    near = sorted(((*_poly_near(l.get("pts") or []), l) for l in lanes), key=lambda x: x[0])
    f["lane"] = None
    if near:
        d, lat, l = near[0]
        f["lane"] = {"id": l.get("id"), "rel": l.get("rel"), "on_route": bool(l.get("on_route")), "kind": l.get("kind"), "d": round(d, 2)}
    routed = [x for x in near if x[2].get("on_route")]
    f["route_lane"] = None
    if routed:
        d, lat, l = routed[0]
        f["route_lane"] = {"id": l.get("id"), "rel": l.get("rel"), "kind": l.get("kind"), "d": round(d, 2), "y": round(-lat, 2)}
    f["on_route"] = bool(routed) and routed[0][0] < ON_LANE_M
    # How far along the planner's line the route lanes go: its first point ahead off every on_route lane.
    f["path_on_route_m"] = None
    if len(route) >= 2 and routed:
        rs = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(route, axis=0).T))])
        s0 = S.route_project(np.zeros((1, 2)), route)[0][0]
        f["path_on_route_m"] = round(float(rs[-1] - s0), 1)
        for p, sp in zip(route, rs):
            if sp < s0:
                continue
            if min(_poly_near(x[2].get("pts") or [], p)[0] for x in routed) > ON_LANE_M:
                f["path_on_route_m"] = round(float(sp - s0), 1)
                break
    f["ans"] = None
    rows = (answer or {}).get("traj") or []
    if rows and len(route) >= 2:
        a = np.asarray(rows, dtype=np.float64)
        sa, la, _ = S.route_project(a[:, 1:3], route)
        s0 = S.route_project(np.zeros((1, 2)), route)[0][0]
        pick = {k: int(np.argmin(np.abs(a[:, 0] - k))) for k in (2.0, 4.0, 8.0)}
        end_on_route = None
        if routed:
            end_on_route = round(min(_poly_near(x[2].get("pts") or [], a[-1, 1:3])[0] for x in routed), 2)
        f["ans"] = {"lat": [round(float(la[pick[k]]), 2) for k in (2.0, 4.0, 8.0)],
                    "v": [round(float(a[pick[k], 4]), 2) for k in (2.0, 4.0, 8.0)],
                    "s8": round(float(sa[-1] - s0), 1), "end_from_route_lane": end_on_route}
    elif (answer or {}).get("stack"):
        f["ans"] = {"stack": True}
    return f


def fmt(f):
    a = f.get("ans") or {}
    ln, rl = f.get("lane") or {}, f.get("route_lane") or {}
    light = f.get("light")
    return (f"t {f['t']:7.2f} v {f['v']:5.2f} off {f['off']:+5.2f} head {f['head']:+.3f} lc {f['lc']:<9} want {f['want_side']:+d} lever {f['lever']:+d} "
            f"lane {ln.get('id')}({'R' if ln.get('on_route') else '-'},{ln.get('rel')},{ln.get('kind', '')[:1]}) "
            f"route_lane {rl.get('id')} y {rl.get('y')} path_on_route {f.get('path_on_route_m')} ahead {f['route_ahead_m']:.0f} "
            f"stop {f['stop'][0]}@{f['stop'][1]:.1f} light {light} | ans lat {a.get('lat')} v {a.get('v')} s8 {a.get('s8')} "
            f"end_off_route_lane {a.get('end_from_route_lane')}{' STACK' if a.get('stack') else ''}")


def teacher_at(teacher, xy, t_hint=None):
    """The teacher's state where it passed the world point xy: time, speed, distance driven, its scene's
    columns, and its lane change events in the 25 s before."""
    if teacher is None or not len(teacher.xy):
        return None
    d = np.hypot(*(teacher.xy - np.asarray(xy)).T)
    i = int(np.argmin(d))
    t = float(teacher.t[i])
    sc = teacher.scene_at(t)
    f = features(sc[1]) if sc else None
    lcs = teacher.events(("lane change start", "lane change done"), t - 25, t + 2)
    near = d < 10
    stood = float(np.sum(np.diff(teacher.t)[near[:-1]] * (np.array([r["ego"][3] for r in teacher.rows])[:-1][near[:-1]] < 0.1)))
    return {"t": round(t, 2), "gap_m": round(float(d[i]), 2), "v": teacher.rows[i]["ego"][3], "s_m": round(float(teacher.dist[i]), 1),
            "stood_within_10m_s": round(stood, 1), "end": teacher.metrics.get("end_reason"),
            "scene": {k: f[k] for k in ("lc", "want_side", "off", "lane", "route_lane", "on_route", "stop", "light", "decision")} if f else None,
            "lane_changes": [[round(e["t"], 1), e["event"], e.get("side")] for e in lcs]}


def classify(ev):
    """A first cause from the evidence (the report says how each rule was checked)."""
    k = ev["kind"]
    w = ev.get("window") or {}
    if k == "left_strip":
        tch = ev.get("teacher") or {}
        teacher_changed = any(e[1] == "lane change start" for e in tch.get("lane_changes") or [])
        if w.get("lc_request_s", 0) >= 2 and (teacher_changed or (w.get("at_apart") or {}).get("on_route") is False):
            return "lane change the policy never makes"
        if w.get("max_off_6s_before_m", 0) > 1.0:
            return "drift off the planner's line" + (" in a junction" if ((w.get("at_apart") or {}).get("lane") or {}).get("kind") == "junction" else "")
        return "kept the planner's line where the teacher went elsewhere"
    if k == "red":
        v = w.get("v_at_crossing", 0)
        if w.get("first_red_decel") is None:
            return "red not in the input in time"
        if w["first_red_decel"] > 3.0:
            return "red seen too late to stop at 3 m/s2"
        if v < 1.6:
            return "crept over the line (answers end at or past it with speed left)"
        if w.get("min_ans_v8_ratio", 1) > 0.5:
            return "never braked"
        return "braked too weakly"
    if k in DEADLOCK:
        return "standing: " + str(w.get("waited_for")).split(",")[0].split(" at ")[0]
    if k == "collision":
        return w.get("contact", "collision")
    return k


DECISION_WINDOW_S = 4.0
DECISION_END_LOOK_S = 30.0
DECISION_OFF_M = 1.5
DECISION_SLOW_MPS = 3.0
DECISION_CREEP_MPS = 1.6
DECISION_OBJECTS_HIGH = 150.0       # w_margin: one step in a crossing hypothesis' C9 margin
DECISION_EXIT_LOOK_S = 40.0          # the planner's lane change requests this long before a left_strip
DECISION_EXIT_LAST_S = 5.0           # the branches in this long before the last request
JUNCTION_JOIN_M = 2.0
STOP_MARGIN_M = MP.Config.stop_margin_m


def junction_spans(scene):
    """The stretches of the scene's route line through junction lanes, [(from, to)] in m along the route
    from the drive axle."""
    route = np.asarray(scene.get("route") or [], dtype=np.float64).reshape(-1, 2)
    if len(route) < 2:
        return []
    s0 = float(S.route_project(np.zeros((1, 2)), route)[0][0])
    spans = []
    for ln in scene.get("lanes") or []:
        p = np.asarray(ln.get("pts") or [], dtype=np.float64).reshape(-1, 2)
        if ln.get("kind") != "junction" or len(p) < 2:
            continue
        s, lat, _ = S.route_project(p, route)
        on = np.abs(lat) < ON_LANE_M
        if on.sum() >= 2:
            spans.append([float(s[on].min()) - s0, float(s[on].max()) - s0])
    merged = []
    for a, b in sorted(spans):
        if merged and a <= merged[-1][1] + JUNCTION_JOIN_M:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return [tuple(m) for m in merged]


def destination_place(scene, front_to_line_m):
    """Where the rig would stand at a destination line front_to_line_m ahead of the front bumper:
    "inside a junction" (the front in a junction stretch of the route), "behind a junction" (the front
    past it, the rig's rear still in it) or None."""
    ego = scene.get("ego") or {}
    trailer = float((ego.get("trailer") or {}).get("length_m") or 0.0)
    front = SC.EGO_FRONT_M + front_to_line_m - STOP_MARGIN_M
    rear = front - SC.EGO_FRONT_M - (trailer if trailer > 0 else SC.EGO_REAR_M)
    for a, b in junction_spans(scene):
        if a <= front <= b:
            return "inside a junction"
        if a < front and b > rear:
            return "behind a junction"
    return None


def _branch_kind(name):
    lateral, _, longitudinal = (name or "/").partition("/")
    return lateral, longitudinal


def neural_cause(ev, run):
    """A cause from the road policy's own decisions (neural.jsonl.gz: chosen branch, branch costs and terms,
    targets, lines, speed and offset from the route line) in the DECISION_WINDOW_S before the event, and the
    evidence it read. None for a run without the log."""
    if not run.neural:
        return None, None
    k, t = ev["kind"], ev["t"]
    rows = run.neural_between(t - DECISION_WINDOW_S, t + 0.05)
    if not rows:
        return "neural: no decision before the event", {}
    last = rows[-1]
    chosen = [r.get("branch") for r in rows]
    lat_kinds = {_branch_kind(b)[0] for b in chosen}
    lon_now = _branch_kind(last.get("branch"))[1]
    offs = [abs(float(r.get("off", 0.0))) for r in rows]
    vs = [float(r.get("v", 0.0)) for r in rows]
    terms = last.get("terms") or {}
    ev_m = {"branch": last.get("branch"), "branches": last.get("branches"), "terms": terms, "targets": last.get("targets"),
            "lines": last.get("lines"), "crossing": last.get("crossing"), "kept": last.get("kept"),
            "off_max": round(max(offs), 2), "v_min": round(min(vs), 2), "v_max": round(max(vs), 2),
            "chosen": dict(collections.Counter(chosen))}
    if k in ("left_strip", "lane_departure", "passed_destination"):
        if k == "passed_destination":
            known = [(min(ln[1] for ln in r.get("lines") or [] if ln[0] in ("route_end", "destination")), r)
                     for r in run.neural_between(t - DECISION_END_LOOK_S, t + 0.05)
                     if any(ln[0] in ("route_end", "destination") for ln in r.get("lines") or [])]
            if not known:
                return "neural: past the destination, no line for it", ev_m
            dist, near = min(known, key=lambda x: abs(x[0]))
            sc = run.scene_at(float(near.get("t", t)))
            place = destination_place(sc[1], dist) if sc else None
            ev_m.update({"end_branch": near.get("branch"), "end_branches": near.get("branches"), "end_terms": near.get("branch_terms"),
                         "end_v": near.get("v"), "end_t": near.get("t"), "end_line_m": dist, "end_junctions": junction_spans(sc[1]) if sc else None})
            where = f" {place}" if place else ""
            return f"neural: past the destination{where} with its line known, {_branch_kind(near.get('branch'))[1]} chosen at the line", ev_m
        asks = [(tt, int((s.get("teacher") or {}).get("want_side", 0) or 0)) for tt, s, _ in run.scenes_between(t - DECISION_EXIT_LOOK_S, t)]
        asks = [(tt, w) for tt, w in asks if w]
        if k == "left_strip" and asks and asks[-1][0] - asks[0][0] >= 2.0:
            # The planner asked for a lane change before the truck left the strip: the route turned off (an
            # exit) from a lane the truck did not reach. Its branches at the last request say why.
            side = "right" if sum(w for _, w in asks) > 0 else "left"
            t_last = asks[-1][0]
            look = run.neural_between(t_last - DECISION_EXIT_LAST_S, t_last + 0.05)
            there = sum(1 for r in look if any(_branch_kind(b)[0] == side for b in r.get("branches") or {}))
            took = sum(1 for r in look if _branch_kind(r.get("branch"))[0] == side)
            ev_m.update({"exit_side": side, "exit_last_request_t": t_last, "exit_first_request_t": asks[0][0],
                         "exit_branch_there": there, "exit_branch_chosen": took, "exit_decisions": len(look)})
            how = "chosen" if took else "there, not chosen" if there else "never there"
            return f"neural: missed the route's exit ({side} lane change), at the last request the {side} branch {how}", ev_m
        if lat_kinds - {"lane"}:
            return "neural: off after a lateral branch", ev_m
        if max(offs) > DECISION_OFF_M and max(vs) >= DECISION_SLOW_MPS:
            return "neural: off the route line while driving (curve, turn)", ev_m
        if max(vs) < DECISION_SLOW_MPS:
            high = float(terms.get("objects", 0.0)) >= DECISION_OBJECTS_HIGH
            return ("neural: slow off the strip, object cost high" if high else "neural: slow off the strip"), ev_m
        return "neural: off suddenly near the route line", ev_m
    if k == "red":
        v = float((ev.get("window") or {}).get("v_at_crossing", vs[-1]))
        lights = [ln for ln in (last.get("lines") or []) if ln[0] == "light"]
        has_stop = any(b.endswith("/stop") for b in (last.get("branches") or {}))
        if lon_now == "stop" or any(_branch_kind(b)[1] == "stop" for b in chosen[-5:]):
            return ("neural: stop branch, crossed slowly" if v < DECISION_CREEP_MPS else "neural: stop branch, crossed at speed"), ev_m
        if not lights and not any(_branch_kind(b)[1] == "stop" for b in (last.get("branches") or {})):
            return "neural: light not in its lines", ev_m
        if not has_stop:
            return "neural: light in its lines, no stop branch", ev_m
        return f"neural: {lon_now} chosen over the stop branch", ev_m
    if k in DEADLOCK:
        stand = run.neural_between(t, t + 20.0) or rows
        b = stand[min(len(stand) - 1, 20)]
        lat, lon = _branch_kind(b.get("branch"))
        ev_m.update({"standing_branch": b.get("branch"), "standing_branches": b.get("branches"), "standing_terms": b.get("branch_terms"),
                     "standing_off": b.get("off"), "standing_crossing": b.get("crossing"), "standing_targets": b.get("targets")})
        if abs(float(b.get("off", 0.0))) > DECISION_OFF_M:
            return "neural: standing beside the route line", ev_m
        if lon == "yield":
            return ("neural: standing in yield, nothing crossing" if not b.get("crossing") else "neural: standing in yield"), ev_m
        if lon == "stop":
            return "neural: standing at a stop target", ev_m
        go = (b.get("branch_terms") or {}).get(f"{lat}/go") or {}
        top = max(go, key=lambda x: go[x]) if go else "?"
        return f"neural: go branch standing ({top} largest)", ev_m
    if k == "collision":
        return f"neural: collision in {last.get('branch')}", ev_m
    return None, ev_m


def analyse(policy_run, teacher_run, plan=None):
    pr, tr = policy_run, teacher_run
    m = pr.metrics
    base = plan["base"] if plan else pr.name.split("__")[0]
    kind = plan["route_kind"] if plan else route_kind(base)
    end = m.get("end_reason", "")
    out = []
    t_end = float(m.get("sim_s", pr.t[-1] if len(pr.t) else 0))
    todo = []
    if not finished({"end": end, "route_kind": kind}):
        t_ev = t_end - LEFT_STRIP_AFTER_S if end == "left_strip" else t_end
        if end in DEADLOCK and len(pr.t):
            v = np.array([r["ego"][3] for r in pr.rows])
            moving = np.flatnonzero(v >= 0.1)
            t_ev = float(pr.t[moving[-1] + 1]) if len(moving) and moving[-1] + 1 < len(pr.t) else t_end
        todo.append((end, t_ev))
    for d in pr.decisions:
        if d.get("event") == "red light crossed":
            todo.append(("red", float(d["t"])))
    for k, t_ev in todo:
        i = pr.row_at(t_ev)
        xy = pr.xy[i] if len(pr.xy) else (0, 0)
        sc = pr.scene_at(t_ev)
        ev = {"run": pr.name, "base": base, "strip": plan["strip"] if plan else base.split("-own-")[0].split("-t")[0],
              "seed": plan["seed"] if plan else int(base.rsplit("-s", 1)[-1]),
              "kind": k, "end": end, "t": round(t_ev, 2), "t_end": round(t_end, 2), "s_m": round(float(pr.dist[i]), 1) if len(pr.dist) else None,
              "xy": [round(float(xy[0]), 1), round(float(xy[1]), 1)], "at": features(sc[1], sc[2]) if sc else None}
        win = [features(s, a) for _, s, a in pr.scenes_between(t_ev - WINDOW_S, t_ev)]
        w = {}
        if k == "left_strip":
            # Where the truck parted from the teacher's driven path for good (TEACHER_PATH_M), the
            # planner's lane change requests and the teacher's lane changes around that place.
            div = None
            if teacher_run is not None and len(teacher_run.xy):
                tpath = teacher_run.xy[::2]
                apart = [(t, s, a) for t, s, a in pr.scenes if t <= t_ev]
                gaps = [_poly_near(tpath, tuple(pr.xy[pr.row_at(t)]))[0] for t, _, _ in apart]
                j = len(gaps)
                while j > 0 and gaps[j - 1] > TEACHER_PATH_M:
                    j -= 1
                div = apart[j][0] if j < len(apart) else None
            w["t_apart"] = div
            t_div = div if div is not None else t_ev
            f_div = features(*pr.scene_at(t_div)[1:]) if pr.scene_at(t_div) else None
            w["at_apart"] = f_div
            before = [features(s, a) for _, s, a in pr.scenes_between(t_div - 30, t_div)]
            lc = [f for f in before if f["lc"] != "none" or f["want_side"]]
            w["lc_request_s"] = round(0.5 * len(lc), 1)
            sides = [f["want_side"] or (1 if f["lc"].endswith("+") else -1 if f["lc"].endswith("-") else 0) for f in lc]
            side = int(np.sign(np.sum(sides))) if sides else 0
            w["lc_side"] = side
            # want_side +1 is right and the ego frame's y is left +: moving over is -side x the answer's lateral.
            mv = [-(f["ans"]["lat"][1]) * side for f in lc if f.get("ans") and "lat" in f["ans"]]
            w["ans_lat4_toward_side_max_m"] = round(max(mv), 2) if mv else None
            w["max_off_6s_before_m"] = round(max((abs(f["off"]) for f in before[-12:]), default=0.0), 2)
            w["max_head_6s_before_rad"] = round(max((abs(f["head"]) for f in before[-12:]), default=0.0), 3)
            w["planner_lc_events"] = [[round(e["t"], 1), e["event"], e.get("side")]
                                      for e in pr.events(("lane change start", "lane change done", "lane change request withdrawn"), t_div - 30, t_div + 2)][-8:]
            if div is not None:
                xy = pr.xy[pr.row_at(div)]
        elif k == "red":
            reds = [f for f in [features(s, a) for _, s, a in pr.scenes_between(t_ev - 15, t_ev)] if f["stop"][0] == 1]
            first = reds[0] if reds else None
            w["first_red_t"] = first["t"] if first else None
            w["first_red"] = {"d": first["stop"][1], "v": first["v"], "light": first["light"]} if first else None
            w["first_red_decel"] = round(first["v"] ** 2 / (2 * max(0.5, first["stop"][1])), 2) if first else None
            ratios = [f["ans"]["v"][2] / max(0.5, f["v"]) for f in reds if f.get("ans") and "v" in f["ans"]]
            w["min_ans_v8_ratio"] = round(min(ratios), 2) if ratios else None
            w["ans_overshoot_m"] = [round(f["ans"]["s8"] - f["stop"][1], 1) for f in reds if f.get("ans") and "s8" in f["ans"]][-8:]
            w["v_at_crossing"] = pr.rows[i]["ego"][3]
            amber = [f for f in [features(s, a) for _, s, a in pr.scenes_between(t_ev - 15, t_ev)] if f["light"] and f["light"][1] == 1]
            w["amber_seen"] = bool(amber)
            w["trace"] = [[f["t"], f["v"], f["stop"], f["light"], (f.get("ans") or {}).get("v")] for f in reds[-6:]]
        elif k in DEADLOCK:
            stand = [features(s, a) for _, s, a in pr.scenes_between(t_ev, t_ev + 20)]
            f0 = stand[min(4, len(stand) - 1)] if stand else ev["at"]
            sc2 = pr.scene_at(f0["t"]) if f0 else None
            lead = S.lead_on_route((sc2[1].get("route") or []), sc2[1].get("objects") or []) if sc2 else math.inf
            reason = {0: "none", 1: "light", 2: "barrier", 3: "destination", 4: "yield", 5: "stop sign"}.get(f0["stop"][0], "?") if f0 else "?"
            w["stop_in_force"] = f0["stop"] if f0 else None
            w["light"] = f0["light"] if f0 else None
            w["lead_on_route_m"] = None if not math.isfinite(lead) else round(lead, 1)
            w["ans_v_while_standing"] = [(f.get("ans") or {}).get("v") for f in stand[:: max(1, len(stand) // 5)]]
            w["off"] = f0["off"] if f0 else None
            w["on_route"] = f0["on_route"] if f0 else None
            short = f0 and f0["stop"][0] == 3 and 0 <= f0["stop"][1] < 40
            w["waited_for"] = (f"lead on route {lead:.1f} m" if math.isfinite(lead) and lead < 25 else
                               f"stood {f0['stop'][1]:.0f} m short of the destination, {f0['off']:+.1f} m beside the line" if short else
                               f"stop {reason} at {f0['stop'][1]:.0f} m" if f0 and f0["stop"][0] else "nothing in the input")
            ev["at"] = f0
        elif k == "collision" and sc:
            lead = S.lead_on_route(sc[1].get("route") or [], sc[1].get("objects") or [])
            objs = sorted(sc[1].get("objects") or [], key=lambda o: math.hypot(o[0], o[1]))
            w["lead_on_route_m"] = None if not math.isfinite(lead) else round(lead, 1)
            w["nearest_obj"] = [round(x, 2) for x in objs[0][:4]] if objs else None
            w["contact"] = "rear-end (lead on the planner's line)" if math.isfinite(lead) and lead < 15 else "other contact"
            pre = [f for f in win if f["t"] >= t_ev - 6]
            w["ans_v8_vs_v"] = [[f["t"], f["v"], (f.get("ans") or {}).get("v")] for f in pre[::2]]
        ev["window"] = w
        ev["teacher"] = teacher_at(tr, xy)
        ev["cause"] = classify(ev)
        cause, evidence = neural_cause(ev, pr)
        if evidence is not None:
            ev["neural"] = evidence
        if cause:
            ev["cause"] = cause
        out.append(ev)
    return out


def events_cmd(args):
    out = Path(args.out)
    path = out / "plan.json"
    runs_by_name = {r["name"]: r for r in json.loads(path.read_text(encoding="utf-8"))["runs"]} if path.exists() else {}
    evs = []
    runs = sorted(p for p in out.glob(f"*__{args.policy}") if (p / "metrics.json").exists())
    for d in runs:
        base = d.name.split("__")[0]
        tdir = out / f"{base}__{args.teacher}"
        teacher = Run(tdir) if (tdir / "metrics.json").exists() else None
        evs += analyse(Run(d), teacher, runs_by_name.get(d.name))
    counts = collections.Counter((e["kind"], e["cause"]) for e in evs)
    if args.json:
        Path(args.json).write_text(json.dumps({"policy": args.policy, "runs": len(runs), "events": evs}, indent=1), encoding="utf-8", newline="\n")
    lines = [f"{args.policy}: {len(runs)} runs, {len(evs)} events", "", "| kind | cause | events |", "|---|---|---|"]
    lines += [f"| {k} | {c} | {n} |" for (k, c), n in sorted(counts.items())]
    per_strip = collections.Counter((e["strip"], e["kind"], e["cause"]) for e in evs)
    lines += ["", "| strip | kind | cause | events |", "|---|---|---|---|"]
    lines += [f"| {s} | {k} | {c} | {n} |" for (s, k, c), n in sorted(per_strip.items())]
    lines += ["", "| run | kind | t | s m | cause | ego lane | route lane | teacher t / v / lane changes |", "|---|---|---|---|---|---|---|---|"]
    for e in evs:
        at, tch = e.get("at") or {}, e.get("teacher") or {}
        ln, rl = at.get("lane") or {}, at.get("route_lane") or {}
        lines.append(f"| {e['base']} | {e['kind']} | {e['t']} | {e['s_m']} | {e['cause']} | {ln.get('id')} {'R' if ln.get('on_route') else '-'} | "
                     f"{rl.get('id')} y {rl.get('y')} | {tch.get('t')} / {tch.get('v')} / {tch.get('lane_changes')} |")
    text = "\n".join(lines) + "\n"
    if args.md:
        Path(args.md).write_text(text, encoding="utf-8", newline="\n")
    print(text)


def trace_cmd(args):
    run = Run(Path(args.out) / args.run)
    for t, s, a in run.scenes:
        if args.t0 <= t <= args.t1:
            print(fmt(features(s, a)))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("events")
    e.add_argument("--out", required=True)
    e.add_argument("--policy", required=True)
    e.add_argument("--teacher", default="teacher")
    e.add_argument("--json", default=None)
    e.add_argument("--md", default=None)
    t = sub.add_parser("trace")
    t.add_argument("--out", required=True)
    t.add_argument("--run", required=True)
    t.add_argument("--from", dest="t0", type=float, default=0.0)
    t.add_argument("--to", dest="t1", type=float, default=1e9)
    args = p.parse_args(argv)
    {"events": events_cmd, "trace": trace_cmd}[args.cmd](args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
