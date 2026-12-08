"""Run yard_sim on every scenario (out/scen) and summarise.

    apps/learn/.venv-cuda/Scripts/python research/yard_parking/run_study.py [--jobs 4]

Runs (below-normal priority, one process per yard and mode):
  park   - every Unload spot, every variant (nominal, vehicle mismatch, speeds, planner limits, empty yard)
  couple - every Load spot, the variants that matter for a bobtail
Writes out/results/<yard>_<mode>.csv, out/traces/ (nominal runs), and report/results.csv, report/table.md,
report/*.png (figures referenced by README.md).
"""
import argparse
import csv
import glob
import math
import os
import statistics
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "build", "sim", "yard_sim.exe")
PARK_VARIANTS = ["nominal", "m1_0.0", "m1_0.9", "l2_7.2", "l2_8.5", "steer_lim_0.75", "steer_gain_0.6", "delay_6", "delay_12",
                 "steer_rate_0.5", "vrev_0.5", "vrev_1.5", "vrev_2.0", "creep_lag_1.0", "beta_40", "beta_60", "no_forward_entry",
                 "empty_yard", "m1_0.9_known", "l2_8.5_known"]
COUPLE_VARIANTS = ["nominal", "m1_0.0", "m1_0.9", "steer_lim_0.75", "steer_gain_0.6", "delay_6", "delay_12", "steer_rate_0.5",
                   "vrev_0.5", "vrev_1.5", "vrev_2.0", "creep_lag_1.0", "empty_yard"]
DIFF = ["Easy", "Medium", "Hard"]
# Stricter completion than S23's reading of the game (1.2 m, 10 deg): lateral, longitudinal, yaw.
STRICT = (.3, .5, 3.0)


def run_one(scen, mode, variants, out_csv, spots):
    traces = ",".join(f"{s}:nominal" for s in spots)
    cmd = [EXE, "--scen", scen, "--mode", mode, "--variants", ",".join(variants), "--out", out_csv,
           "--trace-dir", os.path.join(HERE, "out", "traces"), "--trace", traces]
    flags = getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)
    with open(out_csv[:-4] + ".log", "w") as log:
        r = subprocess.run(cmd, stdout=log, stderr=log, creationflags=flags)
    return out_csv, r.returncode


def load(rows_glob):
    rows = []
    for f in sorted(glob.glob(rows_glob)):
        with open(f, newline="") as fh:
            for r in csv.DictReader(fh):
                for k in list(r):
                    if k not in ("yard", "mode", "depot", "difficulty", "variant", "why"):
                        try:
                            r[k] = float(r[k])
                        except ValueError:
                            pass
                r["yard_short"] = r["yard"].rsplit("_", 1)[0]
                rows.append(r)
    return rows


def strict_ok(r):
    if r["mode"] == "couple":
        return r["success"] == 1
    return r["success"] == 1 and abs(r["err_lat_m"]) <= STRICT[0] and abs(r["err_lon_m"]) <= STRICT[1] and abs(r["err_th_deg"]) <= STRICT[2]


def med(v):
    return statistics.median(v) if v else float("nan")


def fmt(x, d=1):
    return "-" if x != x else f"{x:.{d}f}"


def summary(rows):
    ok = [r for r in rows if r["success"] == 1]
    radial = [math.hypot(r["err_lat_m"], r["err_lon_m"]) for r in ok]
    return dict(
        n=len(rows), ok=len(ok), strict=sum(strict_ok(r) for r in rows),
        plan_med=med([r["first_plan_ms"] for r in rows if r["planned"] == 1]),
        plan_max=max([r["first_plan_ms"] for r in rows if r["planned"] == 1], default=float("nan")),
        replans=sum(r["replans"] for r in rows),
        coarse=sum(1 for r in rows if r.get("first_stage") == 2),
        err_med=med(radial), err_max=max(radial, default=float("nan")),
        lat_max=max([abs(r["err_lat_m"]) for r in ok], default=float("nan")),
        lon_max=max([abs(r["err_lon_m"]) for r in ok], default=float("nan")),
        th_max=max([abs(r["err_th_deg"]) for r in ok], default=float("nan")),
        beta_max=max([r["max_beta_deg"] for r in ok], default=float("nan")),
        cusps_med=med([r["cusps"] for r in ok]), cusps_max=max([r["cusps"] for r in ok], default=float("nan")),
        dist_med=med([r["distance_m"] for r in ok]), time_med=med([r["time_s"] for r in ok]),
        pen_max=max([r["max_penetration_m"] for r in rows], default=float("nan")),
        track_max=max([r["max_lat_m"] for r in ok], default=float("nan")),
    )


def table(f, title, groups, couple=False):
    f.write(f"\n### {title}\n\n")
    err = "오연결 오차(5륜-킹핀) 중앙값 / 최대 m" if couple else "판정점 오차 중앙값 / 최대 m"
    f.write(f"| 묶음 | 성공 | 엄격 기준 성공 | 첫 계획 시간 중앙값 / 최대 ms | 거친 단계 | 재계획 | {err} | 옆 / 앞뒤 / 각도 최대 | 최대 꺾임각 ° | 전환 수 중앙값 / 최대 | 주행 거리 중앙값 m | 걸린 시간 중앙값 s | 최대 침범 m | 추종 오차 최대 m |\n")
    f.write("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n")
    for name, rows in groups:
        if not rows:
            continue
        s = summary(rows)
        f.write(f"| {name} | {s['ok']}/{s['n']} | {s['strict']}/{s['n']} | {fmt(s['plan_med'],0)} / {fmt(s['plan_max'],0)} | {s['coarse']} | {int(s['replans'])} | "
                f"{fmt(s['err_med'],2)} / {fmt(s['err_max'],2)} | {fmt(s['lat_max'],2)} / {fmt(s['lon_max'],2)} / {fmt(s['th_max'],1)} | {fmt(s['beta_max'],0)} | "
                f"{fmt(s['cusps_med'],0)} / {fmt(s['cusps_max'],0)} | {fmt(s['dist_med'],0)} | {fmt(s['time_med'],0)} | {fmt(s['pen_max'],2)} | {fmt(s['track_max'],2)} |\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--skip-run", action="store_true")
    a = ap.parse_args()
    res = os.path.join(HERE, "out", "results")
    os.makedirs(res, exist_ok=True)
    rep = os.path.join(HERE, "report")
    os.makedirs(rep, exist_ok=True)
    import json
    scens = sorted(glob.glob(os.path.join(HERE, "out", "scen", "*.json")))
    if not a.skip_run:
        jobs = []
        for s in scens:
            spots = json.load(open(s, encoding="utf-8"))["spots"]
            name = os.path.splitext(os.path.basename(s))[0]
            jobs.append((s, "park", PARK_VARIANTS, os.path.join(res, f"{name}_park.csv"), [p["index"] for p in spots if p["depot"] == "Unload"]))
            jobs.append((s, "couple", COUPLE_VARIANTS, os.path.join(res, f"{name}_couple.csv"), [p["index"] for p in spots if p["depot"] == "Load"]))
        with ThreadPoolExecutor(a.jobs) as pool:
            for out, code in pool.map(lambda j: run_one(*j), jobs):
                print(os.path.basename(out), "exit", code, flush=True)
    rows = load(os.path.join(res, "*.csv"))
    with open(os.path.join(rep, "results.csv"), "w", newline="") as fh:
        keys = [k for k in rows[0] if k != "yard_short"]
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    park = [r for r in rows if r["mode"] == "park"]
    couple = [r for r in rows if r["mode"] == "couple"]
    with open(os.path.join(rep, "table.md"), "w", encoding="utf-8", newline="\n") as f:
        f.write("# yard_sim 결과 표 (run_study.py가 만듦)\n")
        nom = [r for r in park if r["variant"] == "nominal"]
        table(f, "(a) 후진 주차, 기본(nominal), 난이도별", [(d, [r for r in nom if r["difficulty"] == d]) for d in DIFF] + [("전체", nom)])
        f.write("\n### (a) 후진 주차, 기본, 자리별\n\n| 야드 | 자리 | 난이도 | 성공 | 첫 계획 ms | 확장 수 | 재계획 | 판정점 옆 / 앞뒤 m | 각도 ° | 꺾임각(끝) ° | 최대 꺾임각 ° | 전환 | 거리 m | 시간 s | 최대 침범 m | 실패 이유 |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n")
        for r in sorted(nom, key=lambda r: (DIFF.index(r["difficulty"]), r["yard_short"], r["spot"])):
            f.write(f"| {r['yard_short']} | {int(r['spot'])} | {r['difficulty']} | {int(r['success'])} | {r['first_plan_ms']:.0f} | {int(r['expansions'])} | {int(r['replans'])} | "
                    f"{r['err_lat_m']:+.2f} / {r['err_lon_m']:+.2f} | {r['err_th_deg']:+.1f} | {r['err_beta_deg']:+.1f} | {r['max_beta_deg']:.0f} | {int(r['cusps'])} | {r['distance_m']:.0f} | {r['time_s']:.0f} | {r['max_penetration_m']:.2f} | {r['why']} |\n")
        table(f, "(a) 후진 주차, 쉬운 자리(UnloadEasy), 변형별", [(v, [r for r in park if r["variant"] == v and r["difficulty"] == "Easy"]) for v in PARK_VARIANTS])
        table(f, "(a) 후진 주차, 보통·어려움, 변형별", [(v, [r for r in park if r["variant"] == v and r["difficulty"] != "Easy"]) for v in PARK_VARIANTS])
        cn = [r for r in couple if r["variant"] == "nominal"]
        table(f, "(b) 연결 후진(견인차만), 기본", [("전체", cn)], couple=True)
        f.write("\n### (b) 연결 후진, 기본, 자리별\n\n| 야드 | 자리 | 성공 | 첫 계획 ms | 재계획 | 5륜-킹핀 옆 / 앞뒤 m | 각도 ° | 전환 | 거리 m | 시간 s | 최대 침범 m | 실패 이유 |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n")
        for r in sorted(cn, key=lambda r: (r["yard_short"], r["spot"])):
            f.write(f"| {r['yard_short']} | {int(r['spot'])} | {int(r['success'])} | {r['first_plan_ms']:.0f} | {int(r['replans'])} | {r['err_lat_m']:+.2f} / {r['err_lon_m']:+.2f} | {r['err_th_deg']:+.1f} | "
                    f"{int(r['cusps'])} | {r['distance_m']:.0f} | {r['time_s']:.0f} | {r['max_penetration_m']:.2f} | {r['why']} |\n")
        table(f, "(b) 연결 후진, 변형별", [(v, [r for r in couple if r["variant"] == v]) for v in COUPLE_VARIANTS], couple=True)
    print(os.path.join(rep, "table.md"))
    # Figures: every nominal parking run by difficulty, and the coupling runs.
    py = sys.executable
    plot = os.path.join(HERE, "plot_runs.py")
    tr = os.path.join(HERE, "out", "traces")
    for d in DIFF:
        keys = [f"{r['yard']}__park_{int(r['spot'])}__nominal" for r in park if r["variant"] == "nominal" and r["difficulty"] == d]
        subprocess.run([py, plot, "--traces", tr, "--match", ",".join(keys), "--cols", "4", "--out", os.path.join(rep, f"park_{d.lower()}.png")], check=False)
    keys = [f"{r['yard']}__couple_{int(r['spot'])}__nominal" for r in couple if r["variant"] == "nominal"]
    subprocess.run([py, plot, "--traces", tr, "--match", ",".join(keys), "--cols", "6", "--out", os.path.join(rep, "couple.png")], check=False)


if __name__ == "__main__":
    main()
