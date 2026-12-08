"""S40: the stack's yard planner and follower (S34 headers) on every company yard of the map.

    py -3 research/yard_parking/mass_test.py export        # C6 files of all 807 company items (S33 provider build)
    py -3 research/yard_parking/mass_test.py cases         # the case list (scenes, seeded samples)
    py -3 research/yard_parking/mass_test.py run [--jobs 3] [--cases cases.csv --prefix shard --time-scale 1]
                                                           # mass_yard.exe shards at below-normal priority; resumes
    py -3 research/yard_parking/mass_test.py study         # study_cases.csv: the study's seven yards from their C6 files (vs S34);
                                                           # then run --cases study_cases.csv --prefix study
    py -3 research/yard_parking/mass_test.py retry         # retry_cases.csv: the first plans that hit the time limit;
                                                           # then run --cases retry_cases.csv --prefix retry --time-scale 3;
                                                           # cap_cases.csv (the goal-free ones): run --prefix cap --extra "--guide-cap 250",
                                                           # run --prefix margin --extra "--margin 0.05"
    py -3 research/yard_parking/mass_test.py checks        # checks.csv, checks_fail.csv: start and goal poses (mass_yard --check-only)
    py -3 research/yard_parking/mass_test.py colours       # extract_check/: UI map colours over blocked spots and gates (yard_extract)
    py -3 research/yard_parking/mass_test.py rule          # yards_rule/, rule_cases.csv: a proposed C6 obstacle rule on copies;
                                                           # then run --cases rule_cases.csv --prefix rule
    py -3 research/yard_parking/mass_test.py report        # report/mass_test_tables.md (mass_report.py)
    apps/learn/.venv-cuda/Scripts/python research/yard_parking/mass_test.py figs   # report/mass/failures.png, successes.png
    py -3 research/yard_parking/mass_test.py all           # export, cases, run, checks, colours, report, figs

Outputs under out/mass/ (git-ignored): yards/ (C6), companies.csv, cases.csv, yards.json, results/*.csv, logs/,
traces/ (mass_yard --trace-dir). Figures: mass_plot.py -> report/mass/*.png.
"""
import argparse
import csv
import json
import math
import os
import random
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(HERE, "out", "mass")
YARDS = os.path.join(OUT, "yards")
LOCAL = os.environ.get("LOCALAPPDATA", "")
PROVIDER = os.path.join(LOCAL, "Temp", "s33-provider", "new", "bridge", "build", "map_lane_provider", "Release", "net10.0", "map_lane_provider.dll")
CATALOG_IN = os.path.join(LOCAL, "Temp", "s33-provider", "run1", "companies.csv")
DOTNET = os.path.join(REPO, "research", "tools", "dotnet10", "dotnet.exe")
GAME = r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2"
EXE = os.path.join(HERE, "build-s40", "mass_yard.exe")
BELOW_NORMAL = 0x00004000
SEED = 40


def read_catalog(path=CATALOG_IN):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def export(a):
    os.makedirs(YARDS, exist_ok=True)
    rows = read_catalog()
    uids = ",".join(r["prefab_uid"] for r in rows)
    cmd = [DOTNET, PROVIDER, "--game", GAME, "--export-yard", "--prefab-uid", uids, "--out", YARDS,
           "--export-yard-catalog", os.path.join(OUT, "companies.csv")]
    print(f"export: {len(rows)} company items, command line {sum(len(c) + 3 for c in cmd)} characters", flush=True)
    t0 = time.time()
    with open(os.path.join(OUT, "export.out"), "w", encoding="utf-8") as fo, open(os.path.join(OUT, "export.err"), "w", encoding="utf-8") as fe:
        p = subprocess.run(cmd, stdout=fo, stderr=fe, creationflags=BELOW_NORMAL)
    n = len([f for f in os.listdir(YARDS) if f.endswith(".json")])
    print(f"export: exit {p.returncode} in {time.time() - t0:.0f} s, {n} yard files in {YARDS}")


def yard_files():
    """prefab uid -> yard file (names are <company>_<city>_<prefab uid, 16 hex>.json)."""
    out = {}
    for f in sorted(os.listdir(YARDS)):
        if f.endswith(".json"):
            out[f[:-5].rsplit("_", 1)[1]] = os.path.join(YARDS, f)
    return out


# Sample sizes of the scenes other than easy parking (fixed seed SEED; every yard with an entrance and an
# easy spot parks once on it).
SAMPLES = {"park_medium": 120, "park_hard": 120, "couple": 120, "exit": 120}
S24_SAMPLE = 100   # easy parking again with the research model and plant (S24), same spots


def cases(a):
    files = yard_files()
    cat = read_catalog(os.path.join(OUT, "companies.csv"))
    yards = []
    for r in cat:
        f = files[r["prefab_uid"].rjust(16, "0")]
        y = json.load(open(f, encoding="utf-8"))
        name = os.path.basename(f)[:-5]
        spots = {"easy": [], "medium": [], "hard": [], "load": []}
        for s in y["spots"]:
            spots["load" if s["depot"] == "load" else s["difficulty"]].append(s["index"])
        yards.append(dict(name=name, file=os.path.relpath(f, REPO).replace("\\", "/"), entrances=len(y["entrances"]), spots=spots))
    with_entrance = [y for y in yards if y["entrances"] > 0]
    rng = random.Random(SEED)
    pick = lambda y, kind: random.Random(f"{SEED}-{y['name']}-{kind}").choice(sorted(y["spots"][kind]))
    chosen = {}   # yard name -> list of (tag, scene, spot, model)
    for y in with_entrance:
        if y["spots"]["easy"]:
            chosen.setdefault(y["name"], []).append(("park_easy", "park", pick(y, "easy"), "measured"))
    for tag, kind, scene in (("park_medium", "medium", "park"), ("park_hard", "hard", "park"), ("couple", "load", "couple"), ("exit", "load", "exit")):
        pool = sorted((y for y in with_entrance if y["spots"][kind]), key=lambda y: y["name"])
        for y in rng.sample(pool, min(SAMPLES[tag], len(pool))):
            chosen.setdefault(y["name"], []).append((tag, scene, pick(y, kind), "measured"))
    pool = sorted((y for y in with_entrance if y["spots"]["easy"]), key=lambda y: y["name"])
    for y in rng.sample(pool, min(S24_SAMPLE, len(pool))):
        chosen[y["name"]].append(("park_easy", "park", pick(y, "easy"), "s24"))
    order = sorted(chosen)
    rng.shuffle(order)   # partial runs stay a random sample
    by_name = {y["name"]: y for y in yards}
    n = 0
    with open(os.path.join(OUT, "cases.csv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("case_id,shard,yard_file,scene,tag,spot,entrance,model\n")
        for k, name in enumerate(order):
            for tag, scene, spot, model in chosen[name]:
                f.write(f"{name}__{tag}_{spot}__{model},{k % 3},{by_name[name]['file']},{scene},{tag},{spot},0,{model}\n")
                n += 1
    with open(os.path.join(OUT, "yards.json"), "w", encoding="utf-8") as f:
        json.dump(dict(seed=SEED, samples=SAMPLES, s24_sample=S24_SAMPLE, yards=yards), f)
    counts = {}
    for name in order:
        for c in chosen[name]:
            counts[(c[0], c[3])] = counts.get((c[0], c[3]), 0) + 1
    print(f"cases: {n} in {len(order)} yards ({len(yards)} company items, {len(with_entrance)} with an entrance): "
          + ", ".join(f"{t}/{m} {v}" for (t, m), v in sorted(counts.items())))


STUDY_YARDS = ["40c8c804fe4f1977", "40e3269052cf0001", "40c8c804cd8f0eff", "002935dec6108589", "002935ded3d05db0", "002935deacf0c2d2", "04a675511e0b0001"]


def study_cases(a):
    """The study's seven yards from their C6 files: every Unload spot parked, every Load spot coupled (as S34)."""
    files = yard_files()
    n = 0
    with open(os.path.join(OUT, "study_cases.csv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("case_id,shard,yard_file,scene,tag,spot,entrance,model\n")
        for k, uid in enumerate(STUDY_YARDS):
            y = json.load(open(files[uid], encoding="utf-8"))
            name = os.path.basename(files[uid])[:-5]
            rel = os.path.relpath(files[uid], REPO).replace("\\", "/")
            for s in y["spots"]:
                tag, scene = ("couple", "couple") if s["depot"] == "load" else ("park_" + s["difficulty"], "park")
                f.write(f"{name}__{tag}_{s['index']}__measured,{n % 3},{rel},{scene},{tag},{s['index']},0,measured\n")
                n += 1
    print(f"study cases: {n}")


def retry_cases(a):
    """The measured runs whose first plan hit the time limit, again with --time-scale (a loaded machine or a real dead end)."""
    sys.path.insert(0, HERE)
    import mass_report
    rows = [r for r in mass_report.load("shard") if r["model"] == "measured" and r["first_why"] == "time limit"]
    if any("goal_clear" in r for r in rows):
        # Every one whose goal pose is free, and a seeded handful whose goal pose is blocked (expected to fail again).
        blocked = sorted((r for r in rows if r.get("goal_clear") == 0), key=lambda r: r["case_id"])
        rows = [r for r in rows if r.get("goal_clear") != 0] + random.Random(SEED).sample(blocked, min(6, len(blocked)))
    by = {}
    with open(os.path.join(OUT, "cases.csv"), encoding="utf-8") as f:
        for c in csv.DictReader(f):
            by[c["case_id"]] = c
    with open(os.path.join(OUT, "retry_cases.csv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("case_id,shard,yard_file,scene,tag,spot,entrance,model\n")
        for k, r in enumerate(sorted(rows, key=lambda r: r["case_id"])):
            c = by[r["case_id"]]
            f.write(f"{c['case_id']},{k % 3},{c['yard_file']},{c['scene']},{c['tag']},{c['spot']},{c['entrance']},{c['model']}\n")
    print(f"retry cases: {len(rows)}")
    # The goal-free ones alone, for runs with one planner setting changed (run --cases cap_cases.csv --prefix cap
    # --extra "--guide-cap 250"; --prefix margin --extra "--margin 0.05").
    free = [r for r in sorted(rows, key=lambda r: r["case_id"]) if r.get("goal_clear") == 1]
    with open(os.path.join(OUT, "cap_cases.csv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("case_id,shard,yard_file,scene,tag,spot,entrance,model\n")
        for k, r in enumerate(free):
            c = by[r["case_id"]]
            f.write(f"{c['case_id']},{k % 3},{c['yard_file']},{c['scene']},{c['tag']},{c['spot']},{c['entrance']},{c['model']}\n")
    print(f"goal-free time-limit cases: {len(free)}")


def run(a):
    os.makedirs(os.path.join(OUT, "results"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "logs"), exist_ok=True)
    procs = []
    for i in range(a.jobs):
        cmd = [EXE, "--cases", os.path.join(OUT, a.cases), "--out", os.path.join(OUT, "results", f"{a.prefix}{i}.csv"), "--shard", str(i), "--shards", str(a.jobs),
               "--time-scale", str(a.time_scale)] + a.extra.split()
        log = open(os.path.join(OUT, "logs", f"{a.prefix}{i}.log"), "a", encoding="utf-8")
        procs.append((subprocess.Popen(cmd, cwd=REPO, stdout=log, stderr=subprocess.STDOUT, creationflags=BELOW_NORMAL), log))
    t0 = time.time()
    for p, log in procs:
        p.wait()
        log.close()
    print(f"run: {a.jobs} shard(s) done in {time.time() - t0:.0f} s, exit codes {[p.returncode for p, _ in procs]}")


def checks(a):
    """Start and goal poses of every case without planning (mass_yard --check-only) -> out/mass/checks.csv; then the
    same over the failed runs -> checks_fail.csv (with the tractor-only and bent-hitch columns)."""
    sys.path.insert(0, HERE)
    import mass_report
    for name in ("checks.csv", "checks_fail.csv"):
        if os.path.exists(os.path.join(OUT, name)):
            os.remove(os.path.join(OUT, name))
    subprocess.run([EXE, "--check-only", "--cases", os.path.join(OUT, "cases.csv"), "--out", os.path.join(OUT, "checks.csv")],
                   cwd=REPO, creationflags=BELOW_NORMAL, check=True)
    fail = {r["case_id"] for r in mass_report.load("shard") if not r["success"]}
    with open(os.path.join(OUT, "cases.csv"), encoding="utf-8") as f:
        src = list(csv.DictReader(f))
    with open(os.path.join(OUT, "fail_cases.csv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("case_id,shard,yard_file,scene,tag,spot,entrance,model\n")
        for c in src:
            if c["case_id"] in fail:
                f.write(f"{c['case_id']},0,{c['yard_file']},{c['scene']},{c['tag']},{c['spot']},{c['entrance']},{c['model']}\n")
    subprocess.run([EXE, "--check-only", "--cases", os.path.join(OUT, "fail_cases.csv"), "--out", os.path.join(OUT, "checks_fail.csv")],
                   cwd=REPO, creationflags=BELOW_NORMAL, check=True)


def colours(a):
    """The research extractor (yard_extract, reads the game folder only) over the yards whose failure is a blocked
    start or goal, for the UI map colours of the polygons (C6 obstacles carry none) -> out/mass/extract_check/."""
    sys.path.insert(0, HERE)
    import mass_report
    rows = [r for r in mass_report.load("shard") if r["model"] == "measured" and r["cause"] in ("goal_blocked", "start_collision", "boxed_in")]
    uids = sorted({r["yard"].rsplit("_", 1)[1] for r in rows})
    dll = os.path.join(HERE, "build", "extract", "Release", "net10.0", "yard_extract.dll")
    subprocess.run([DOTNET, dll, "--game", GAME, "--yards", ",".join(uids), "--out", os.path.join(OUT, "extract_check")],
                   cwd=REPO, creationflags=BELOW_NORMAL, check=True)


def rule(a):
    """A proposed C6 obstacle rule tried on copies of the C6 files (out/mass/yards_rule/): an obstacle polygon is
    dropped when it contains 2 of the 3 points 2, 6.8 and 11.6 m ahead of a non-custom spot point on its axis
    (a spot stands in it), or a point of an entrance axis 0.5-4.5 m inside (the gate passes through it). Then
    the failed runs again on those files (rule_cases.csv; run --cases rule_cases.csv --prefix rule)."""
    from matplotlib.path import Path
    sys.path.insert(0, HERE)
    import mass_report
    dst = os.path.join(OUT, "yards_rule")
    os.makedirs(dst, exist_ok=True)
    n_poly = n_spot = n_gate = 0
    changed = set()
    for fn in sorted(os.listdir(YARDS)):
        with open(os.path.join(YARDS, fn), encoding="utf-8") as f:
            y = json.load(f)
        keep = []
        for o in y["obstacles"]:
            P = Path(o)
            spot = gate = False
            for s in y["spots"]:
                if s.get("ppd_type") == "custom":
                    continue
                c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
                if sum(P.contains_point((s["x"] + d * c, s["y"] + d * sn)) for d in (2, 6.8, 11.6)) >= 2:
                    spot = True
                    break
            for e in y["entrances"]:
                c, sn = math.cos(e["yaw_in"]), math.sin(e["yaw_in"])
                if any(P.contains_point((e["x"] + d * c, e["y"] + d * sn)) for d in (0.5, 1.5, 2.5, 3.5, 4.5)):
                    gate = True
            n_poly += 1
            n_spot += spot
            n_gate += gate and not spot
            if not (spot or gate):
                keep.append(o)
        if len(keep) < len(y["obstacles"]):
            changed.add(fn[:-5])
        y["obstacles"] = keep
        with open(os.path.join(dst, fn), "w", encoding="utf-8", newline="\n") as f:
            json.dump(y, f)
    print(f"rule: {n_poly} obstacle polygons, dropped {n_spot} (a spot stands in it) + {n_gate} (on an entrance axis)")
    rows = mass_report.load("shard")
    fail = {r["case_id"] for r in rows if not r["success"]}
    # Plus a seeded sample of successes in the yards the rule changed (does it break or slow any?).
    ok = sorted(r["case_id"] for r in rows if r["success"] and r["model"] == "measured" and r["yard"] in changed)
    keep_ok = set(random.Random(SEED).sample(ok, min(60, len(ok))))
    with open(os.path.join(OUT, "cases.csv"), encoding="utf-8") as f:
        src = [c for c in csv.DictReader(f) if c["case_id"] in fail or c["case_id"] in keep_ok]
    with open(os.path.join(OUT, "rule_cases.csv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("case_id,shard,yard_file,scene,tag,spot,entrance,model\n")
        for k, c in enumerate(src):
            yf = c["yard_file"].replace("/out/mass/yards/", "/out/mass/yards_rule/")
            f.write(f"{c['case_id']},{k % 3},{yf},{c['scene']},{c['tag']},{c['spot']},{c['entrance']},{c['model']}\n")
    print(f"rule cases: {len(src)} ({len(fail)} failed, {len(keep_ok)} of {len(ok)} successes in the {len(changed)} changed yards)")
    # The start and goal checks on the changed files, for the causes of what still fails.
    if os.path.exists(os.path.join(OUT, "checks_rule.csv")):
        os.remove(os.path.join(OUT, "checks_rule.csv"))
    subprocess.run([EXE, "--check-only", "--cases", os.path.join(OUT, "rule_cases.csv"), "--out", os.path.join(OUT, "checks_rule.csv"), "--shard", "0", "--shards", "1"],
                   cwd=REPO, creationflags=BELOW_NORMAL, check=True)


def figs(a):
    """One measured failure per cause (seeded pick) plus a success of each of couple and exit, traced in one
    process into out/mass/traces, drawn into report/mass/*.png by mass_plot.py."""
    sys.path.insert(0, HERE)
    import mass_report
    rows = [r for r in mass_report.load("shard") if r["model"] == "measured"]
    rng = random.Random(SEED)
    fail, ok = [], []
    for c in mass_report.CAUSES:
        rs = sorted((r for r in rows if r["cause"] == c), key=lambda r: r["case_id"])
        if rs:
            fail.append((rng.choice(rs), mass_report.CAUSE_EN[c]))
    for t in ("couple", "exit", "park_hard"):
        rs = sorted((r for r in rows if r["tag"] == t and r["success"] and r["cusps"] >= 1), key=lambda r: r["case_id"])
        if rs:
            ok.append((rng.choice(rs), "success"))
    by = {}
    with open(os.path.join(OUT, "cases.csv"), encoding="utf-8") as f:
        for c in csv.DictReader(f):
            by[c["case_id"]] = c
    picks = fail + ok
    with open(os.path.join(OUT, "fig_cases.csv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("case_id,shard,yard_file,scene,tag,spot,entrance,model\n")
        for r, _ in picks:
            c = by[r["case_id"]]
            f.write(f"{c['case_id']},0,{c['yard_file']},{c['scene']},{c['tag']},{c['spot']},{c['entrance']},{c['model']}\n")
    traces = os.path.join(OUT, "traces")
    tmp = os.path.join(OUT, "results_fig.csv")
    if os.path.exists(tmp):
        os.remove(tmp)
    subprocess.run([EXE, "--cases", os.path.join(OUT, "fig_cases.csv"), "--out", tmp, "--trace-dir", traces], cwd=REPO, creationflags=BELOW_NORMAL, check=True)
    import mass_plot
    os.makedirs(os.path.join(HERE, "report", "mass"), exist_ok=True)
    title = lambda r, what: f"{r['yard'].rsplit('_', 1)[0]} {r['tag']} {r['spot']}: {what}"
    for name, group, cols in (("failures", fail, 3), ("successes", ok, 3)):
        if group:
            mass_plot.main(["--traces", traces, "--cases", ";".join(f"{r['case_id']}={title(r, w)}" for r, w in group),
                            "--out", os.path.join(HERE, "report", "mass", name + ".png"), "--cols", str(cols), "--size", "3.3"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["export", "cases", "study", "retry", "run", "checks", "colours", "rule", "report", "figs", "all"])
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--cases", default="cases.csv", help="case file under out/mass")
    ap.add_argument("--prefix", default="shard", help="results/<prefix><i>.csv")
    ap.add_argument("--time-scale", type=float, default=1.0, help="planner time budgets x this (mass_yard --time-scale)")
    ap.add_argument("--extra", default="", help="more mass_yard options, e.g. \"--guide-cap 250\" or \"--margin 0.05\"")
    a = ap.parse_args()
    if a.what in ("export", "all"):
        export(a)
    if a.what in ("cases", "all"):
        cases(a)
    if a.what == "study":
        study_cases(a)
    if a.what == "retry":
        retry_cases(a)
    if a.what in ("run", "all"):
        run(a)
    if a.what in ("checks", "all"):
        checks(a)
    if a.what in ("colours", "all"):
        colours(a)
    if a.what == "rule":
        rule(a)
    if a.what in ("report", "all"):
        import mass_report
        mass_report.main([])
    if a.what in ("figs", "all"):
        figs(a)


if __name__ == "__main__":
    main()
