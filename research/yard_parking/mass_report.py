"""S40 mass test summary: out/mass/results/*.csv (mass_yard) -> report/mass_test_tables.md and numbers the
report (report/mass_test.md, written by hand around these tables) quotes.

    py -3 research/yard_parking/mass_report.py [--prefix shard] [--out report/mass_test_tables.md]

Failure causes (first match):
  start_collision   part of the rig at the start lies in a blocked cell (start_penetration_m > 0). The planner does
                    not report it as "start in collision": its check collision_free(..., 0) never fails on grid
                    cells (clearance() is 0 inside blocked cells, the test is clearance < margin); the search then
                    ends with "no path" after one expansion
  start_margin      the start is free but closer than the planner's margin (0.15 m) to blocked space, and the first
                    plan found no path: every motion primitive fails the margin at once
  goal_blocked      the plan failed and the rig standing on the goal (trailer straight on the spot, tractor ahead;
                    couple: the tractor under the kingpin; exit: in the corridor) is in collision (mass_yard
                    --check-only, checks.csv): the target is unreachable whatever the search does
  spot_outside      the plan failed and half or more of the spot's 13.6 m trailer box lies outside every outline
                    (park: the target spot; couple and exit: the Load spot)
  boxed_in          the first plan exhausted its search ("no path") within 2 000 expansions: the start's
                    surroundings admit almost no motion
  time_limit        the first plan ran out of time (20 s) or expansions (600 000)
  no_path           the first plan exhausted its search otherwise
  replan_failed     a plan after a replan signal failed
  follow            the closed loop failed after a good plan: too many replans, the final check, or the
                    closed loop's 900 s
"""
import argparse
import collections
import csv
import glob
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out", "mass")
TAGS = ["park_easy", "park_medium", "park_hard", "couple", "exit"]
TAG_KO = {"park_easy": "주차 쉬움", "park_medium": "주차 보통", "park_hard": "주차 어려움", "couple": "연결", "exit": "나가기"}
CAUSES = ["start_collision", "start_margin", "goal_blocked", "spot_outside", "boxed_in", "time_limit", "no_path", "replan_failed", "follow"]
CAUSE_KO = {"start_collision": "시작이 충돌(차체가 막힌 칸에 걸침)", "start_margin": "시작이 여유 0.15 m 안(첫 확장에서 끝)", "goal_blocked": "목표 자세가 막힘", "spot_outside": "자리가 윤곽 밖", "boxed_in": "시작 둘레가 막힘(확장 2,000 미만에 경로 없음)",
            "time_limit": "시간 끝(20 s)", "no_path": "경로 없음", "replan_failed": "재계획 실패", "follow": "추종 이탈(재계획 4번 넘음·마지막 오차)"}


CAUSE_EN = {"start_collision": "start in collision", "goal_blocked": "goal pose blocked", "start_margin": "start within the 0.15 m margin", "spot_outside": "spot outside the outline",
            "boxed_in": "boxed in (no path, < 2000 expansions)", "time_limit": "time limit (20 s)", "no_path": "no path",
            "replan_failed": "replan failed", "follow": "follower gave up"}


def load(prefix="shard", checks_file="checks.csv"):
    rows = []
    for f in sorted(glob.glob(os.path.join(OUT, "results", prefix + "*.csv"))):
        with open(f, encoding="utf-8") as fh:
            rows += list(csv.DictReader(fh))
    checks = {}
    cf = os.path.join(OUT, checks_file or "-")
    if checks_file and os.path.exists(cf):  # checks.csv describes the original C6 files; checks_rule.csv yards_rule/
        with open(cf, encoding="utf-8") as fh:
            checks = {c["case_id"]: c for c in csv.DictReader(fh)}
    for r in rows:
        r["tag"] = r["case_id"].split("__")[1].rsplit("_", 1)[0]
        c = checks.get(r["case_id"])
        if c:
            r["goal_clear"], r["goal_margin_ok"], r["goal_penetration_m"] = int(c["goal_clear"]), int(c["goal_margin_ok"]), float(c["goal_penetration_m"])
        for k in ("success", "planned", "first_stage", "first_expansions", "plans", "replans", "plan_cusps", "cusps", "spot_in_outline",
                  "start_clear", "start_margin_ok", "invalid_trajectories", "entrances", "grid_nx", "grid_ny"):
            r[k] = int(r[k]) if r.get(k, "") != "" else 0
        for k in ("first_plan_ms", "plan_ms", "plan_length_m", "distance_m", "time_s", "max_beta_deg", "max_penetration_m", "max_lat_m", "err_lon_m",
                  "err_lat_m", "err_th_deg", "grid_ms", "world_ms", "prepare_ms", "spot_box_blocked", "spot_box_outside", "start_penetration_m",
                  "goal_dist_m", "max_point_gap_m", "wall_s"):
            r[k] = float(r[k]) if r.get(k, "") != "" else float("nan")
        r["err_m"] = math.hypot(r["err_lon_m"], r["err_lat_m"])
        r["cause"] = cause(r)
    return rows


def cause(r):
    if r["success"]:
        return ""
    fw = r["first_why"]
    if fw == "start in collision" or (not r["planned"] and r["start_penetration_m"] > 0):
        return "start_collision"
    if not r["planned"]:
        if fw == "no path" and not r["start_margin_ok"]:
            return "start_margin"
        if r.get("goal_clear") == 0:
            return "goal_blocked"
        if r["spot_box_outside"] >= .5:
            return "spot_outside"
        if fw == "no path" and r["first_expansions"] < 2000:
            return "boxed_in"
        if fw in ("time limit", "expansion limit"):
            return "time_limit"
        return "no_path"
    if r["why"].startswith("replan:"):
        return "replan_failed"
    return "follow"


def pct(xs, q):
    xs = sorted(x for x in xs if not math.isnan(x))
    if not xs:
        return float("nan")
    k = (len(xs) - 1) * q / 100
    lo, hi = math.floor(k), math.ceil(k)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def wilson(k, n, z=1.96):
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (100 * (c - h), 100 * (c + h))


def strict_ok(r):
    if r["scene"] == "park":
        return r["success"] and abs(r["err_lat_m"]) <= .3 and abs(r["err_lon_m"]) <= .5 and abs(r["err_th_deg"]) <= 3
    return r["success"]


def f0(x):
    return "–" if math.isnan(x) else f"{x:.0f}"


def f2(x):
    return "–" if math.isnan(x) else f"{x:.2f}"


def tables(rows, f, model="measured"):
    sel = [r for r in rows if r["model"] == model]
    by = collections.defaultdict(list)
    for r in sel:
        by[r["tag"]].append(r)
    f.write(f"\n### 장면·난이도별 성공률 (모형 {model})\n\n")
    f.write("| 장면 | 실행 | 성공 | 성공률 (95% 구간) | 엄격 기준 | 첫 계획 성공 | 거친 단계로 찾음 | 재계획 있음 | 전환 수 중앙값 / 최대 | 최대 꺾임각 ° | 최대 침범 m | 주행 거리 중앙값 m | 걸린 시간 중앙값 s |\n")
    f.write("|---|---|---|---|---|---|---|---|---|---|---|---|---|\n")
    for t in TAGS + ["all"]:
        rs = sel if t == "all" else by.get(t, [])
        if not rs:
            continue
        n, k = len(rs), sum(r["success"] for r in rs)
        lo, hi = wilson(k, n)
        ok = [r for r in rs if r["success"]]
        f.write(f"| {TAG_KO.get(t, '전체')} | {n} | {k} | {100 * k / n:.1f} % ({lo:.0f}–{hi:.0f}) | {sum(strict_ok(r) for r in rs)} | {sum(r['planned'] for r in rs)} | "
                f"{sum(r['planned'] and r['first_stage'] == 2 for r in rs)} | {sum(r['replans'] > 0 for r in rs)} | "
                f"{f0(pct([r['cusps'] for r in ok], 50))} / {max([r['cusps'] for r in ok], default=0)} | {f0(max([r['max_beta_deg'] for r in ok], default=float('nan')))} | "
                f"{f2(max([r['max_penetration_m'] for r in ok], default=float('nan')))} | {f0(pct([r['distance_m'] for r in ok], 50))} | {f0(pct([r['time_s'] for r in ok], 50))} |\n")
    f.write(f"\n### 계획 시간 (모형 {model}; ms; 첫 계획 = 입구에서 정차한 채 한 번, 준비 = 목표마다 휴리스틱 표 두 개)\n\n")
    f.write("| 장면 | 첫 계획 p50 / p90 / p99 / 최대 | 시간 한도(20 s)에 걸림 | 확장 한도 | 준비 p50 / p90 / p99 | 준비 + 첫 계획 p50 / p90 / p99 | 성공한 실행의 계획 합 p50 / p90 / p99 |\n")
    f.write("|---|---|---|---|---|---|---|\n")
    for t in TAGS + ["all"]:
        rs = sel if t == "all" else by.get(t, [])
        if not rs:
            continue
        fp = [r["first_plan_ms"] for r in rs]
        pr = [r["prepare_ms"] for r in rs]
        tot = [r["prepare_ms"] + r["first_plan_ms"] for r in rs]
        ok = [r["plan_ms"] for r in rs if r["success"]]
        tl = sum(r["first_why"] == "time limit" for r in rs)
        el = sum(r["first_why"] == "expansion limit" for r in rs)
        f.write(f"| {TAG_KO.get(t, '전체')} | {f0(pct(fp, 50))} / {f0(pct(fp, 90))} / {f0(pct(fp, 99))} / {f0(max(fp))} | {tl} ({100 * tl / len(rs):.1f} %) | {el} | "
                f"{f0(pct(pr, 50))} / {f0(pct(pr, 90))} / {f0(pct(pr, 99))} | {f0(pct(tot, 50))} / {f0(pct(tot, 90))} / {f0(pct(tot, 99))} | "
                f"{f0(pct(ok, 50))} / {f0(pct(ok, 90))} / {f0(pct(ok, 99))} |\n")
    f.write(f"\n### 끝 오차 (모형 {model}; 닫힌 고리가 끝까지 간 실행)\n\n")
    f.write("주차는 판정점(킹핀 뒤 12.111 m)과 자리점, 나가기는 같은 점과 입구 밖 목표점, 연결은 5륜과 킹핀입니다. 판정은 주차 반경 1.2 m·10°(S23 후보), 나가기 반경 1.0 m·10°(이 시험의 기준), 연결 옆 0.25·앞뒤 0.5 m·5°(가정)입니다.\n\n")
    f.write("| 장면 | 끝까지 간 실행 | 판정 안 | 오차 m p50 / p90 / 최대 | 옆 최대 m | 앞뒤 최대 m | 방향 최대 ° | 0.3 m 안 | 0.3–0.6 m | 0.6–1.2 m | 1.2 m 밖 | 판정 반경 대비 p90 |\n")
    f.write("|---|---|---|---|---|---|---|---|---|---|---|---|\n")
    for t in TAGS:
        rs = [r for r in by.get(t, []) if r["planned"] and (r["success"] or r["why"] == "final error (truth)")]
        if not rs:
            continue
        e = [r["err_m"] for r in rs]
        lim = 1.2 if t.startswith("park") else (1.0 if t == "exit" else .5)
        b = [sum(x <= .3 for x in e), sum(.3 < x <= .6 for x in e), sum(.6 < x <= 1.2 for x in e), sum(x > 1.2 for x in e)]
        f.write(f"| {TAG_KO[t]} | {len(rs)} | {sum(r['success'] for r in rs)} | {f2(pct(e, 50))} / {f2(pct(e, 90))} / {f2(max(e))} | "
                f"{f2(max(abs(r['err_lat_m']) for r in rs))} | {f2(max(abs(r['err_lon_m']) for r in rs))} | {max(abs(r['err_th_deg']) for r in rs):.1f} | "
                f"{b[0]} | {b[1]} | {b[2]} | {b[3]} | {100 * pct(e, 90) / lim:.0f} % |\n")
    f.write(f"\n### 실패 원인 (모형 {model})\n\n")
    f.write("| 원인 | " + " | ".join(TAG_KO[t] for t in TAGS) + " | 합 |\n|---|" + "---|" * (len(TAGS) + 1) + "\n")
    for c in CAUSES:
        cells = [sum(r["cause"] == c for r in by.get(t, [])) for t in TAGS]
        if sum(cells):
            f.write(f"| {CAUSE_KO[c]} | " + " | ".join(str(x) for x in cells) + f" | {sum(cells)} |\n")
    cells = [sum(not r["success"] for r in by.get(t, [])) for t in TAGS]
    f.write("| 실패 합 | " + " | ".join(str(x) for x in cells) + f" | {sum(cells)} |\n")
    cells = [len(by.get(t, [])) for t in TAGS]
    f.write("| 실행 | " + " | ".join(str(x) for x in cells) + f" | {sum(cells)} |\n")
    # Follow failures in detail.
    fol = [r for r in sel if r["cause"] in ("follow", "replan_failed")]
    if fol:
        f.write("\n추종 쪽 실패의 마지막 까닭: " + ", ".join(f"{k} {v}" for k, v in collections.Counter(r["why"] for r in fol).most_common()) + "\n")
        f.write("재계획 신호(실패한 실행 전체): " + ", ".join(f"{k} {v}" for k, v in collections.Counter(x for r in fol for x in r["replan_reasons"].split(";") if x).most_common()) + "\n")


def worst(rows, f, cat_rows):
    sel = [r for r in rows if r["model"] == "measured"]
    desc = {}
    for c in cat_rows:
        desc[c["company"] + "_" + c["city"] + "_" + c["prefab_uid"].rjust(16, "0")] = c["descriptor"]
    by_desc = collections.defaultdict(list)
    for r in sel:
        by_desc[desc.get(r["yard"], "?")].append(r)
    f.write("\n### 서술자별 실패(측정 모형, 실패 2개 이상)\n\n| 서술자 | 야드 수(시험한) | 실행 | 실패 | 원인 |\n|---|---|---|---|---|\n")
    items = sorted(by_desc.items(), key=lambda kv: (-sum(not r["success"] for r in kv[1]), kv[0]))
    for d, rs in items:
        nf = sum(not r["success"] for r in rs)
        if nf < 2:
            continue
        f.write(f"| `{d}` | {len(set(r['yard'] for r in rs))} | {len(rs)} | {nf} | " +
                ", ".join(f"{CAUSE_KO[k].split('(')[0]} {v}" for k, v in collections.Counter(r["cause"] for r in rs if r["cause"]).most_common()) + " |\n")
    by_yard = collections.defaultdict(list)
    for r in sel:
        by_yard[r["yard"]].append(r)
    f.write("\n### 실패가 둘 이상인 야드\n\n| 야드 | 서술자 | 실패 / 실행 | 실패한 장면(원인) |\n|---|---|---|---|\n")
    for y, rs in sorted(by_yard.items(), key=lambda kv: (-sum(not r["success"] for r in kv[1]), kv[0])):
        nf = sum(not r["success"] for r in rs)
        if nf < 2:
            continue
        f.write(f"| {y} | `{desc.get(y, '?')}` | {nf} / {len(rs)} | " + ", ".join(f"{TAG_KO[r['tag']]}({CAUSE_KO[r['cause']].split('(')[0]})" for r in rs if not r["success"]) + " |\n")
    f.write("\n### 쉬운 주차 실패 전부\n\n| 야드 | 서술자 | 자리 | 원인 | 첫 계획 까닭 / 마지막 까닭 | 첫 계획 ms | 확장 | 자리 상자 막힘 / 윤곽 밖 | 시작 여유 0.15 m | 목표 거리 m |\n|---|---|---|---|---|---|---|---|---|---|\n")
    for r in sorted((r for r in sel if r["tag"] == "park_easy" and not r["success"]), key=lambda r: (r["cause"], r["yard"])):
        f.write(f"| {r['yard']} | `{desc.get(r['yard'], '?')}` | {r['spot']} | {CAUSE_KO[r['cause']].split('(')[0]} | {r['first_why'] or '–'} / {r['why']} | {f0(r['first_plan_ms'])} | "
                f"{r['first_expansions']} | {r['spot_box_blocked']:.2f} / {r['spot_box_outside']:.2f} | {'예' if r['start_margin_ok'] else '아니오'} | {r['goal_dist_m']:.0f} |\n")


def compare_models(rows, f):
    m = {(r["yard"], r["spot"]): r for r in rows if r["model"] == "measured" and r["tag"] == "park_easy"}
    s = {(r["yard"], r["spot"]): r for r in rows if r["model"] == "s24" and r["tag"] == "park_easy"}
    keys = sorted(set(m) & set(s))
    if not keys:
        return
    both = sum(m[k]["success"] and s[k]["success"] for k in keys)
    only_m = [k for k in keys if m[k]["success"] and not s[k]["success"]]
    only_s = [k for k in keys if s[k]["success"] and not m[k]["success"]]
    f.write(f"\n### 측정 모형 대 S24 연구 모형(쉬운 주차, 같은 {len(keys)}자리)\n\n")
    f.write("| 모형 | 성공 | 첫 계획 성공 | 첫 계획 ms p50 / p90 / 최대 | 확장 p50 | 재계획 있음 | 끝 오차 p50 / 최대 m | 최대 꺾임각 ° | 걸린 시간 p50 s |\n|---|---|---|---|---|---|---|---|---|\n")
    for name, d in (("측정", m), ("S24", s)):
        rs = [d[k] for k in keys]
        ok = [r for r in rs if r["success"]]
        fp = [r["first_plan_ms"] for r in rs]
        f.write(f"| {name} | {len(ok)}/{len(rs)} | {sum(r['planned'] for r in rs)} | {f0(pct(fp, 50))} / {f0(pct(fp, 90))} / {f0(max(fp))} | {f0(pct([r['first_expansions'] for r in rs], 50))} | "
                f"{sum(r['replans'] > 0 for r in rs)} | {f2(pct([r['err_m'] for r in ok], 50))} / {f2(max([r['err_m'] for r in ok], default=float('nan')))} | "
                f"{f0(max([r['max_beta_deg'] for r in ok], default=float('nan')))} | {f0(pct([r['time_s'] for r in ok], 50))} |\n")
    f.write(f"\n둘 다 성공 {both}, 측정만 성공 {len(only_m)}, S24만 성공 {len(only_s)}.")
    diffs = [(k, m[k], s[k]) for k in only_m + only_s]
    if diffs:
        f.write(" 갈린 자리: " + "; ".join(f"{k[0]} {k[1]}(측정 {'성공' if a['success'] else a['why']}, S24 {'성공' if b['success'] else b['why']})" for k, a, b in diffs))
    ratio = [m[k]["first_plan_ms"] / max(s[k]["first_plan_ms"], 1) for k in keys if m[k]["planned"] and s[k]["planned"]]
    exp = [m[k]["first_expansions"] / max(s[k]["first_expansions"], 1) for k in keys if m[k]["planned"] and s[k]["planned"]]
    if ratio:
        f.write(f"\n\n두 모형 모두 계획한 {len(ratio)}자리에서 측정/S24 비: 첫 계획 시간 중앙값 {pct(ratio, 50):.2f}, 확장 수 중앙값 {pct(exp, 50):.2f}.\n")


def extra(rows, f):
    """Success against entrance kind, widened entrances, number of entrances, goal distance, yard size; spots outside outlines."""
    sel = [r for r in rows if r["model"] == "measured"]
    gap = {}
    for r in sel:
        if r["yard"] not in gap:
            y = json.load(open(os.path.join(OUT, "yards", r["yard"] + ".json"), encoding="utf-8"))
            e = y["entrances"][0]
            gap[r["yard"]] = (e.get("outline_gap_m") or 0.0, e.get("how", ""))
    def line(label, rs):
        n, k = len(rs), sum(r["success"] for r in rs)
        tl = sum(r["cause"] == "time_limit" for r in rs)
        st = sum(r["cause"] in ("start_collision", "start_margin") for r in rs)
        if not rs:
            return f"| {label} | 0 | – | – | – | – |\n"
        return (f"| {label} | {n} | {k} ({100 * k / n:.0f} %) | {tl} | {st} | "
                f"{f0(pct([r['first_plan_ms'] for r in rs], 50))} / {f0(pct([r['first_plan_ms'] for r in rs], 90))} |\n")
    f.write("\n### 무엇과 함께 실패가 느는가(측정 모형, 모든 장면)\n\n| 묶음 | 실행 | 성공 | 시간 끝 | 시작 충돌·여유 | 첫 계획 ms p50 / p90 |\n|---|---|---|---|---|---|\n")
    for how in ("node_joins_road", "node_joins_prefab", "prefab_exit"):
        f.write(line(f"입구 {how}", [r for r in sel if gap[r["yard"]][1] == how]))
    f.write(line("입구를 10 m로 넓혀 찾음(outline_gap_m > 3)", [r for r in sel if gap[r["yard"]][0] > 3]))
    f.write(line("입구 1개", [r for r in sel if r["entrances"] == 1]))
    f.write(line("입구 2개 이상", [r for r in sel if r["entrances"] >= 2]))
    for lo, hi in ((0, 40), (40, 70), (70, 100), (100, 1e9)):
        f.write(line(f"시작–목표 직선 거리 {lo}–{'' if hi > 1e8 else hi} m", [r for r in sel if lo <= r["goal_dist_m"] < hi]))
    for lo, hi in ((0, 1.5e6), (1.5e6, 4e6), (4e6, 1e12)):
        f.write(line(f"격자 {lo / 1e6:.1f}–{'' if hi > 1e11 else f'{hi / 1e6:.1f}'} M칸", [r for r in sel if lo <= r["grid_nx"] * r["grid_ny"] < hi]))
    for t in TAGS:
        rs = [r for r in sel if r["tag"] == t]
        out1 = [r for r in rs if not r["spot_in_outline"]]
        out5 = [r for r in rs if r["spot_box_outside"] >= .5]
        blk = [r for r in rs if r["spot_box_blocked"] >= .5]
        f.write(line(f"{TAG_KO[t]}: 자리점이 윤곽 밖", out1))
        f.write(line(f"{TAG_KO[t]}: 자리 상자 절반 이상 윤곽 밖", out5))
        f.write(line(f"{TAG_KO[t]}: 자리 상자 절반 이상 막힘(지울 앞)", blk))


def candidates(rows, f, cat_rows):
    """Common descriptors and their success; yards where every tested scene succeeded quickly (game test candidates)."""
    sel = [r for r in rows if r["model"] == "measured"]
    desc = {c["company"] + "_" + c["city"] + "_" + c["prefab_uid"].rjust(16, "0"): c["descriptor"] for c in cat_rows}
    n_items = collections.Counter(c["descriptor"] for c in cat_rows)
    by_desc = collections.defaultdict(list)
    for r in sel:
        by_desc[desc.get(r["yard"], "?")].append(r)
    f.write("\n### 흔한 서술자(회사 item 8곳 이상)의 성공(측정 모형, 모든 장면)\n\n| 서술자 | 회사 item | 실행 | 성공 | 쉬운 주차 성공 | 첫 계획 ms p50 / 최대 | 실패 원인 |\n|---|---|---|---|---|---|---|\n")
    for d, n in n_items.most_common():
        if n < 8:
            break
        rs = by_desc.get(d, [])
        if not rs:
            continue
        easy = [r for r in rs if r["tag"] == "park_easy"]
        fp = [r["first_plan_ms"] for r in rs]
        f.write(f"| `{d}` | {n} | {len(rs)} | {sum(r['success'] for r in rs)} | {sum(r['success'] for r in easy)}/{len(easy)} | {f0(pct(fp, 50))} / {f0(max(fp))} | "
                + ", ".join(f"{CAUSE_KO[k].split('(')[0]} {v}" for k, v in collections.Counter(r["cause"] for r in rs if r["cause"]).most_common()) + " |\n")
    by_yard = collections.defaultdict(list)
    for r in sel:
        by_yard[r["yard"]].append(r)
    good = []
    for y, rs in by_yard.items():
        tags = {r["tag"] for r in rs}
        if len(tags) >= 3 and all(r["success"] for r in rs):
            good.append((max(r["first_plan_ms"] + r["prepare_ms"] for r in rs), y, rs))
    good.sort()
    f.write("\n### 시험한 장면이 셋 이상이고 모두 성공한 야드(준비 + 첫 계획 최대가 짧은 순, 앞 20개)\n\n| 야드 | 서술자 | 장면 | 준비 + 첫 계획 최대 ms | 전환 수 최대 | 끝 오차 최대 m |\n|---|---|---|---|---|---|\n")
    for t, y, rs in good[:20]:
        f.write(f"| {y} | `{desc.get(y, '?')}` | {', '.join(TAG_KO[r['tag']] for r in sorted(rs, key=lambda r: TAGS.index(r['tag'])))} | {t:.0f} | "
                f"{max(r['cusps'] for r in rs)} | {max(r['err_m'] for r in rs):.2f} |\n")
    f.write(f"\n(이런 야드는 모두 {len(good)}곳)\n")


def retry(f):
    rows = load("retry")
    if not rows:
        return
    f.write("\n### 시간 끝 실패의 재시도(계획 시간 한도 3배: 세밀 9 s, 전체 60 s, 재계획 24 s; 같은 부하)\n\n")
    f.write("| 묶음 | 재시도 | 성공 | 첫 계획 성공 | 첫 계획 ms p50 / 최대(성공한 것) | 여전히 시간 끝 | 다른 실패 |\n|---|---|---|---|---|---|---|\n")
    groups = [("전체", rows)]
    if any("goal_clear" in r for r in rows):
        groups += [("목표 자세가 막힘", [r for r in rows if r.get("goal_clear") == 0]), ("목표 자세가 비어 있음", [r for r in rows if r.get("goal_clear") == 1])]
    for label, rs in groups:
        if not rs:
            continue
        okp = [r["first_plan_ms"] for r in rs if r["planned"]]
        f.write(f"| {label} | {len(rs)} | {sum(r['success'] for r in rs)} | {sum(r['planned'] for r in rs)} | {f0(pct(okp, 50))} / {f0(max(okp, default=float('nan')))} | "
                f"{sum(r['first_why'] == 'time limit' for r in rs)} | {sum((not r['success']) and r['first_why'] != 'time limit' for r in rs)} |\n")
    found = sorted((r for r in rows if r["planned"]), key=lambda r: r["first_plan_ms"])
    if found:
        f.write("\n한도를 늘려 찾은 실행: " + "; ".join(f"{r['yard'].rsplit('_', 1)[0]} {r['tag']} {r['spot']} {r['first_plan_ms'] / 1000:.0f} s"
                                                 f"(확장 {r['first_expansions']:,}, {'성공' if r['success'] else r['why']})" for r in found) + "\n")


def goal_detail(rows, f):
    """Failures whose goal (or exit start) pose is blocked: which body, and whether a bent hitch would clear it
    (mass_yard --check-only over the failures, out/mass/checks_fail.csv)."""
    cf = os.path.join(OUT, "checks_fail.csv")
    if not os.path.exists(cf):
        return
    with open(cf, encoding="utf-8") as fh:
        ck = {c["case_id"]: c for c in csv.DictReader(fh)}
    sel = [r for r in rows if r["model"] == "measured" and r["cause"] == "goal_blocked" and r["case_id"] in ck]
    if not sel:
        return
    tr = [float(ck[r["case_id"]]["goal_tractor_penetration_m"]) for r in sel]
    tot = [float(ck[r["case_id"]]["goal_penetration_m"]) for r in sel]
    park = [r for r in sel if r["scene"] != "couple"]
    bent0 = [r for r in park if float(ck[r["case_id"]]["goal_bent_penetration_m"]) <= 0]
    bent_small = [r for r in park if float(ck[r["case_id"]]["goal_bent_penetration_m"]) <= .25]
    f.write(f"\n### 목표 자세가 막힌 실패 {len(sel)}개: 어느 몸체가, 꺾으면 비는가\n\n")
    f.write(f"- 막힌 몸체: 트랙터 침범이 전체 침범과 같은 것 {sum(abs(a - b) < 1e-6 for a, b in zip(tr, tot))}/{len(sel)}(트레일러 상자는 목표 자리로 비워져 있음). "
            f"침범 깊이 p50 {pct(tot, 50):.2f} m, 최대 {max(tot):.2f} m.\n")
    f.write(f"- 주차·나가기 {len(park)}개 중 트레일러를 자리에 둔 채 트랙터를 킹핀 둘레로 −50..50°(5° 간격) 돌리면 침범 0이 되는 것 {len(bent0)}, 0.25 m 이하 {len(bent_small)}.\n\n")
    f.write("| 야드 | 장면 | 자리 | 침범 m(곧게) | 꺾었을 때 최소 m(각 °) | 자리 상자 막힘(지울 앞) |\n|---|---|---|---|---|---|\n")
    for r in sorted(sel, key=lambda r: (r["tag"], r["yard"])):
        c = ck[r["case_id"]]
        f.write(f"| {r['yard']} | {TAG_KO[r['tag']]} | {r['spot']} | {float(c['goal_penetration_m']):.2f} | "
                f"{float(c['goal_bent_penetration_m']):.2f} ({float(c['goal_bent_deg']):.0f}) | {r['spot_box_blocked']:.2f} |\n")


def spot_cover(f):
    """Map-wide: spots whose trailer box (2 of the points 2, 6.8, 11.6 m ahead of the spot point) or the tractor's
    place ahead (15.5 or 18.5 m) lies in a C6 obstacle polygon. Custom spots left out."""
    from matplotlib.path import Path
    files = sorted(glob.glob(os.path.join(OUT, "yards", "*.json")))
    if not files:
        return
    tot, in_tr, in_tc = collections.Counter(), collections.Counter(), collections.Counter()
    yards, polys, polys_spot = set(), 0, 0
    for fn in files:
        with open(fn, encoding="utf-8") as fh:
            y = json.load(fh)
        obs = [Path(o) for o in y["obstacles"]]
        polys += len(obs)
        has = [False] * len(obs)
        for s in y["spots"]:
            if s.get("ppd_type") == "custom":
                continue
            key = "load" if s["depot"] == "load" else "park_" + str(s["difficulty"])
            tot[key] += 1
            c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
            ptr = [(s["x"] + a * c, s["y"] + a * sn) for a in (2, 6.8, 11.6)]
            ptc = [(s["x"] + a * c, s["y"] + a * sn) for a in (15.5, 18.5)]
            a1 = a2 = False
            for k, o in enumerate(obs):
                if sum(o.contains_point(p) for p in ptr) >= 2:
                    a1 = has[k] = True
                if any(o.contains_point(p) for p in ptc):
                    a2 = True
            in_tr[key] += a1
            in_tc[key] += a2
            if a1 or a2:
                yards.add(fn)
        polys_spot += sum(has)
    f.write(f"\n### 지도 전체: 장애물 다각형 안에 선 자리(C6 파일 {len(files)}개, custom 자리 뺌)\n\n| 자리 | 수 | 트레일러 상자가 다각형 안 | 트랙터 자리(앞 15.5·18.5 m)가 다각형 안 |\n|---|---|---|---|\n")
    for k in ("park_easy", "park_medium", "park_hard", "load"):
        f.write(f"| {k} | {tot[k]} | {in_tr[k]} ({100 * in_tr[k] / max(tot[k], 1):.1f} %) | {in_tc[k]} ({100 * in_tc[k] / max(tot[k], 1):.1f} %) |\n")
    f.write(f"\n이런 자리가 있는 야드 {len(yards)}곳. 장애물 다각형 {polys}개 중 자리(트레일러 상자)를 품은 것 {polys_spot}개.\n")


def colours(rows, f):
    """UI map colours of the polygons over the failing spots and gates (the research extractor's JSON in
    out/mass/extract_check; C6 obstacles carry no colour)."""
    from matplotlib.path import Path
    ed = os.path.join(OUT, "extract_check")
    if not os.path.isdir(ed):
        return
    ext = {os.path.basename(p)[:-5]: p for p in glob.glob(os.path.join(ed, "*.json"))}
    sel = [r for r in rows if r["model"] == "measured" and r["cause"] in ("goal_blocked", "start_collision", "boxed_in") and r["yard"] in ext]
    if not sel:
        return
    seen, out = set(), []
    for r in sorted(sel, key=lambda r: (r["cause"], r["yard"])):
        key = (r["yard"], r["spot"], r["scene"], r["cause"])
        if key in seen:
            continue
        seen.add(key)
        with open(ext[r["yard"]], encoding="utf-8") as fh:
            y = json.load(fh)
        with open(os.path.join(OUT, "yards", r["yard"] + ".json"), encoding="utf-8") as fh:
            c6 = json.load(fh)
        mp = y["map_points"]
        loops, done = [], set()
        for p in mp:
            if p["road_size"] != "Polygon" or p["index"] in done:
                continue
            loop, cur, prev = [], p["index"], None
            while cur not in loop:
                loop.append(cur)
                nb = [n for n in mp[cur]["neighbors"] if 0 <= n < len(mp) and mp[n]["road_size"] == "Polygon" and n != prev]
                if not nb:
                    break
                prev, cur = cur, nb[0]
            done.update(loop)
            if len(loop) >= 3:
                loops.append((str(p["color"]), bool(p.get("road_over")), [mp[i]["position"] for i in loop]))
        at_gate = r["cause"] in ("start_collision", "boxed_in") and r["scene"] != "exit"
        if at_gate:
            e = c6["entrances"][0]
            n = (math.cos(e["yaw_in"]), math.sin(e["yaw_in"]))
            pts = [(e["x"] + d * n[0], e["y"] + d * n[1]) for d in (0.5, 1.5, 2.5, 3.5)]
        else:
            s = [s for s in c6["spots"] if s["index"] == int(r["spot"])][0]
            c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
            pts = [(s["x"] + a * c, s["y"] + a * sn) for a in (3, 6.8, 11, 15.5, 18.5)]
        hits = []
        for col, over, pl in loops:
            if over:
                continue  # the outline (Light, road_over)
            if any(Path(pl).contains_point(p) for p in pts):
                xs, ys = [q[0] for q in pl], [q[1] for q in pl]
                hits.append(f"{col} {max(xs) - min(xs):.0f}×{max(ys) - min(ys):.0f} m")
        out.append((r, "입구 안 0.5–3.5 m" if at_gate else "자리(뒤끝에서 3–18.5 m)", hits))
    f.write("\n### 막은 다각형의 UI 지도 색(연구 추출기 `yard_extract`로 다시 읽음; 윤곽(Light, road_over) 뺌)\n\n| 원인 | 장면 | 야드 | 자리 | 본 곳 | 덮은 다각형(색, 크기) |\n|---|---|---|---|---|---|\n")
    cols = collections.Counter()
    for r, where, hits in out:
        for h in hits:
            cols[h.split()[0]] += 1
        f.write(f"| {CAUSE_KO[r['cause']].split('(')[0]} | {TAG_KO[r['tag']]} | {r['yard']} | {r['spot']} | {where} | {'; '.join(hits) or '없음'} |\n")
    f.write("\n색별 수: " + ", ".join(f"{k} {v}" for k, v in cols.most_common()) + "(9·10은 추출기에 이름이 없는 색 번호)\n")


def variants(f):
    """The time-limit failures whose goal pose is free, again with one planner setting changed (results/cap*.csv:
    --guide-cap 250; results/margin*.csv: --margin 0.05; both at the 20 s limit) next to the 3x time retry."""
    groups = [("시간 한도 3배(60 s)", "retry"), ("`guide_cap_m` 90 → 250 m", "cap"), ("여유 `margin_m` 0.15 → 0.05 m", "margin")]
    have = [(label, {r["case_id"]: r for r in load(p)}) for label, p in groups]
    have = [(label, d) for label, d in have if d]
    if len(have) < 2:
        return
    ids = set.intersection(*(set(d) for _, d in have))
    if not ids:
        return
    f.write(f"\n### 목표가 빈 시간 끝 {len(ids)}개: 설정 하나씩 바꿔 다시(같은 부하, 3개 프로세스)\n\n| 바꾼 것 | 성공 | 첫 계획 ms p50 / 최대(성공한 것) | 준비 ms p50 / 최대 | 시간 끝 | 확장 한도 | 경로 없음 |\n|---|---|---|---|---|---|---|\n")
    for label, d in have:
        rs = [d[i] for i in ids]
        okp = [r["first_plan_ms"] for r in rs if r["planned"]]
        pr = [r["prepare_ms"] for r in rs]
        c = collections.Counter(r["first_why"] for r in rs if not r["planned"])
        f.write(f"| {label} | {sum(r['success'] for r in rs)} | {f0(pct(okp, 50))} / {f0(max(okp, default=float('nan')))} | {f0(pct(pr, 50))} / {f0(max(pr))} | "
                f"{c['time limit']} | {c['expansion limit']} | {c['no path']} |\n")
    f.write("\n| 야드 | 장면 | 자리 | 목표 거리 m | " + " | ".join(label for label, _ in have) + " |\n|---|---|---|---|" + "---|" * len(have) + "\n")
    for i in sorted(ids):
        r0 = have[0][1][i]
        cells = []
        for _, d in have:
            r = d[i]
            cells.append(f"성공 {r['first_plan_ms'] / 1000:.0f} s" if r["success"] else f"{r['first_why']} {r['first_plan_ms'] / 1000:.0f} s")
        f.write(f"| {r0['yard'].rsplit('_', 1)[0]} | {TAG_KO[r0['tag']]} | {r0['spot']} | {r0['goal_dist_m']:.0f} | " + " | ".join(cells) + " |\n")


def rule_table(rows, f):
    """The failed runs and a sample of successes again on C6 copies with the proposed obstacle rule
    (mass_test.py rule: polygons a spot stands in, or on an entrance axis, dropped; results/rule*.csv)."""
    after = {r["case_id"]: r for r in load("rule", "checks_rule.csv")}
    if not after:
        return
    before = {r["case_id"]: r for r in rows}
    sel = [(before[i], after[i]) for i in after if i in before and before[i]["model"] == "measured"]
    failed = [(b, a) for b, a in sel if not b["success"]]
    good = [(b, a) for b, a in sel if b["success"]]
    f.write("\n### 제안한 C6 장애물 규칙으로 다시(자리가 선 다각형과 입구 축 위 다각형을 뺀 C6 사본)\n\n")
    f.write("| 처음 원인 | 실패 | 규칙 뒤 성공 | 규칙 뒤 남은 원인 |\n|---|---|---|---|\n")
    for c in CAUSES:
        g = [(b, a) for b, a in failed if b["cause"] == c]
        if not g:
            continue
        rest = collections.Counter(a["cause"] for b, a in g if not a["success"])
        f.write(f"| {CAUSE_KO[c].split('(')[0]} | {len(g)} | {sum(a['success'] for b, a in g)} | "
                + (", ".join(f"{CAUSE_KO[k].split('(')[0]} {v}" for k, v in rest.most_common()) or "–") + " |\n")
    f.write(f"| 합 | {len(failed)} | {sum(a['success'] for b, a in failed)} | |\n")
    if good:
        r1 = [a["first_plan_ms"] / max(b["first_plan_ms"], 1) for b, a in good if a["success"]]
        f.write(f"\n바뀐 야드의 성공 {len(good)}개(시드 40 표본)는 규칙 뒤 {sum(a['success'] for b, a in good)}개 성공, 첫 계획 시간 비(뒤/앞) 중앙값 {pct(r1, 50):.2f}, "
                f"p90 {pct(r1, 90):.2f}, 끝 오차 최대 {max((a['err_m'] for b, a in good if a['success']), default=float('nan')):.2f} m. "
                + ("규칙 뒤 실패: " + "; ".join(f"{b['yard'].rsplit('_', 1)[0]} {b['tag']} {b['spot']} {a['why']}" for b, a in good if not a["success"]) if any(not a["success"] for b, a in good) else "") + "\n")
    # Success rates per scene if the rule's results replaced the failed runs.
    f.write("\n규칙 뒤 결과로 실패를 바꿔 넣은 장면별 성공률(측정 모형): " + ", ".join(
        f"{TAG_KO[t]} {sum(1 for r in rows if r['model'] == 'measured' and r['tag'] == t and (r['success'] or after.get(r['case_id'], {}).get('success')))}"
        f"/{sum(1 for r in rows if r['model'] == 'measured' and r['tag'] == t)}" for t in TAGS) + "\n")


def study(rows, f):
    if not rows:
        return
    f.write("\n### 연구 야드 7곳 재현(이 도구, C6 파일, 측정 모형) 대 S34 헤더 시험\n\n| 방식 | 성공 | 첫 계획 ms p50 / 최대 | 끝 오차 p50 / 최대 m | 실패 |\n|---|---|---|---|---|\n")
    for scene in ("park", "couple"):
        rs = [r for r in rows if r["scene"] == scene]
        ok = [r for r in rs if r["success"]]
        fp = [r["first_plan_ms"] for r in rs]
        f.write(f"| {scene} | {len(ok)}/{len(rs)} | {f0(pct(fp, 50))} / {f0(max(fp, default=float('nan')))} | {f2(pct([r['err_m'] for r in ok], 50))} / {f2(max([r['err_m'] for r in ok], default=float('nan')))} | "
                + "; ".join(f"{r['yard'].rsplit('_', 1)[0]} {r['spot']} {r['why']}" for r in rs if not r["success"]) + " |\n")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--prefix", default="shard")
    ap.add_argument("--out", default=os.path.join(HERE, "report", "mass_test_tables.md"))
    a = ap.parse_args(argv)
    rows = load(a.prefix)
    with open(os.path.join(OUT, "companies.csv"), encoding="utf-8") as fh:
        cat_rows = list(csv.DictReader(fh))
    with open(a.out, "w", encoding="utf-8", newline="\n") as f:
        f.write("# 지도 전체 회사 야드 대량 시험의 표 (mass_report.py가 만듦; 설명은 mass_test.md)\n")
        no_ent = [c for c in cat_rows if int(c["entrances"] or 0) == 0]
        f.write(f"\n회사 item {len(cat_rows)}개 중 입구가 없는 {len(no_ent)}개(자리 Load {sum(int(c['load']) for c in no_ent)}, 쉬움 {sum(int(c['easy']) for c in no_ent)}, "
                f"보통 {sum(int(c['medium']) for c in no_ent)}, 어려움 {sum(int(c['hard']) for c in no_ent)})는 돌리지 않았습니다(원인 '입구 없음': "
                + ", ".join(f"{k} {v}" for k, v in collections.Counter(c["entrance_miss"] for c in no_ent).most_common()) + f"). 실행 {len(rows)}개.\n")
        tables(rows, f, "measured")
        compare_models(rows, f)
        worst(rows, f, cat_rows)
        goal_detail(rows, f)
        colours(rows, f)
        spot_cover(f)
        extra(rows, f)
        candidates(rows, f, cat_rows)
        retry(f)
        variants(f)
        rule_table(rows, f)
        study(load("study"), f)
    # Machine-readable summary for the hand-written report.
    summ = {}
    for t in TAGS:
        rs = [r for r in rows if r["model"] == "measured" and r["tag"] == t]
        if rs:
            summ[t] = dict(n=len(rs), ok=sum(r["success"] for r in rs), causes=dict(collections.Counter(r["cause"] for r in rs if r["cause"])))
    json.dump(summ, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"), indent=1)
    print(a.out, len(rows), "rows")
    for t, v in summ.items():
        print(t, v)


if __name__ == "__main__":
    main(sys.argv[1:])
