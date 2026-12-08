"""Compare the stack headers' closed loop (S34, tests/yard_parking_test.cpp --study) with this study's
yard_sim results (report/results.csv, nominal rows).

    tests/build-s34/yard_parking_test.exe --study research/yard_parking --models s24 --out research/yard_parking/out/header/s24.csv
    tests/build-s34/yard_parking_test.exe --study research/yard_parking --models measured --out research/yard_parking/out/header/measured.csv
    apps/learn/.venv-cuda/Scripts/python research/yard_parking/compare_header.py [--extra <label>=<csv> ...]

Writes report/header_table.md: per source (yard_sim nominal, header with the S24 model, header with the
measured model, and any --extra runs) the summary table of run_study.py for parking by difficulty and
for coupling, then the spots whose outcome differs between the sources.
"""
import argparse
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_study  # noqa: E402

DIFF = run_study.DIFF


def rows_of(path, variant=None):
    rows = run_study.load(path)
    if variant:
        rows = [r for r in rows if r["variant"] == variant]
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--extra", action="append", default=[], help="label=csv of another header run")
    ap.add_argument("--out", default=os.path.join(HERE, "report", "header_table.md"))
    a = ap.parse_args()
    sources = [("yard_sim (S24, 2026-12-01)", rows_of(os.path.join(HERE, "report", "results.csv"), "nominal")),
               ("헤더 + S24 모형", rows_of(os.path.join(HERE, "out", "header", "s24.csv"))),
               ("헤더 + 측정 모형", rows_of(os.path.join(HERE, "out", "header", "measured.csv")))]
    for e in a.extra:
        label, path = e.split("=", 1)
        sources.append((label, rows_of(path)))
    with open(a.out, "w", encoding="utf-8", newline="\n") as f:
        f.write("# 헤더로 옮긴 계획·추종의 결과 (compare_header.py가 만듦)\n")
        park_groups, couple_groups = [], []
        for label, rows in sources:
            park = [r for r in rows if r["mode"] == "park"]
            couple = [r for r in rows if r["mode"] == "couple"]
            for d in DIFF:
                park_groups.append((f"{label}: {d}", [r for r in park if r["difficulty"] == d]))
            park_groups.append((f"{label}: 전체", park))
            couple_groups.append((label, couple))
        run_study.table(f, "(a) 후진 주차", park_groups)
        run_study.table(f, "(b) 연결 후진", couple_groups, couple=True)
        # Trajectory checks of the header runs.
        f.write("\n### 궤적 검사(헤더 실행)\n\n| 출처 | 실행 | validate() 실패 | 점 간격 최대 m |\n|---|---|---|---|\n")
        for label, rows in sources[1:]:
            inv = sum(int(r.get("invalid_trajectories", 0) or 0) for r in rows)
            gap = max([float(r.get("max_point_gap_m", 0) or 0) for r in rows], default=float("nan"))
            f.write(f"| {label} | {len(rows)} | {inv} | {gap:.3f} |\n")
        # Spots whose outcome differs.
        key = lambda r: (r["yard_short"], r["mode"], int(r["spot"]))
        by = [{key(r): r for r in rows} for _, rows in sources]
        keys = sorted(set().union(*[set(b) for b in by]))
        f.write("\n### 자리별: 성공(판정 후보)·엄격 기준이 출처마다 다른 자리, 또는 재계획이 있는 자리\n\n")
        f.write("| 야드 | 방식 | 자리 | 난이도 | " + " | ".join(label for label, _ in sources) + " |\n")
        f.write("|---|---|---|---|" + "---|" * len(sources) + "\n")
        for k in keys:
            cells, outcomes, replans = [], set(), 0
            diff = ""
            for b in by:
                r = b.get(k)
                if r is None:
                    cells.append("-")
                    continue
                diff = r["difficulty"]
                ok, strict = int(r["success"]), int(run_study.strict_ok(r))
                outcomes.add((ok, strict))
                replans += int(r["replans"])
                cells.append(f"{'성공' if ok else '실패 ' + r['why']}{'' if strict or not ok else ' (엄격 밖)'}, 계획 {r['first_plan_ms']:.0f} ms, 재계획 {int(r['replans'])}, "
                             f"옆 {r['err_lat_m']:+.2f} / 앞뒤 {r['err_lon_m']:+.2f} m / {r['err_th_deg']:+.1f}°, 전환 {int(r['cusps'])}")
            if len(outcomes) > 1 or replans:
                f.write(f"| {k[0]} | {k[1]} | {k[2]} | {diff} | " + " | ".join(cells) + " |\n")
    print(a.out)


if __name__ == "__main__":
    main()
