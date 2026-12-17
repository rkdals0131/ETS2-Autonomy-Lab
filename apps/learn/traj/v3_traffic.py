"""Stage 3 traffic plans and cache. Run from the repository root."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from .v3_collect import DEV, TRAIN, RIGS, start_point

ROOT = Path("apps/learn/runs/v3-stage3-v2")
DEV_RUN = "dev-v2"


def source(role):
    return DEV_RUN if role == "dev" else role


def road_start(lane, s):
    xy = np.array(lane["points"])[:, :2]
    d = np.r_[0., np.linalg.norm(np.diff(xy, axis=0), axis=1).cumsum()]
    i = np.searchsorted(d, s)
    dx, dy = xy[i]-xy[i-1]
    return [*(np.interp(s, d, col) for col in xy.T), math.degrees(math.atan2(dy, dx))]


def runs(role):
    dev = role == "dev"
    from itertools import cycle
    rigs = cycle(RIGS)
    for i, name in enumerate(DEV if dev else TRAIN):
        strip = json.loads((Path("apps/sim/out")/("maps-"+name[:3])/(name+".strip.json")).read_text(encoding="utf8"))
        lanes = {l["id"]: l for l in json.loads(Path(strip["graph"]).read_text(encoding="utf8"))["lanes"]
                 if l["kind"] == "road" and l.get("on_route")}
        parallel = [l for l in lanes.values() if l["left"] in lanes and l["length_m"] > 110
                    and lanes[l["left"]]["length_m"] > 100 and not l["right"]]
        single = [l for l in lanes.values() if l["lanes_in_group"] == 1 and l["length_m"] > 80]
        def episode(case, start, speed, seconds, extra, seed):
            rig = "single" if dev else next(rigs)
            args = ["--graph", strip["graph"], "--map-name", name, "--route", strip["route"],
                    "--seed", str(seed), "--seconds", str(seconds), "--ets2-parity",
                    "--start", ",".join(map(str, start)), "--start-speed", str(speed), "--sample-every", "0.1",
                    "--set-speed", "90", "--max-standing-s", "120", "--overtake",
                    "auto" if case.startswith("natural") else "confirm", *extra]
            for key in ("junctions", "signals"):
                if strip.get(key):
                    args.extend(["--"+key, strip[key]])
            base = name+"-"+case
            return dict(name=base, base=base, strip=name, case=case, route_kind="own", rig=rig,
                        seed=seed, args=args, phase=1, policy="v3-teacher", dump=dev,
                        mppi_args=f"--samples 2048 --collect-rig traffic-{rig}")
        for part in range(1 if dev else 3):
            extra = ["--density", str(5 if dev else 4+part), "--spawn-route", str(180+30*part),
                     "--spawn-branch", "60", "--ai-speed", str(45 if dev else 35+10*part)]
            # The Hannover middle start is already inside the crossing approach.
            entry = name == "s51-han-12S" and part == 1
            yield episode("natural"+str(part)+("-entry" if entry else ""),
                          start_point(strip, 0 if entry else part), 30 if entry else (30, 38, 26)[part],
                          420 if dev else 70, extra, 451000 if dev else 730000+i*10+part)
        if dev and name not in ("s47-sd-calais", "s57-munchen", "s42-sd-dijon"):
            continue
        if not dev or name == "s47-sd-calais":
            lane = max(single or lanes.values(), key=lambda l: l["length_m"])
            # Frankfurt's longest single lane leaves only 24 m of provider lookahead.
            if name == "s68-frankfurt":
                lane = next(l for l in single if l["length_m"] > 120)
            for j, case in enumerate(("follow", "stop")):
                if dev and case == "follow":
                    # Straight approach and its only successor are single-lane roads.
                    # 39 m + 21 s at 5 m/s stays before the next junction (149 m).
                    straight = lanes["r:641f931b8050001:b:0"]
                    extra = ["--no-traffic", "--inject",
                             f"lane={straight['id']};s=39;at=0;speed=18;initial=18"]
                    yield episode(case, road_start(straight, 10.), 30, 21, extra, 750000+i*10)
                    continue
                rule = "stand=1" if j else f"speed={25+i%3*5};initial={25+i%3*5}"
                extra = ["--no-traffic", "--inject", f"lane={lane['id']};s=60;at=0;{rule}"]
                yield episode(case+("-entry" if name == "s68-frankfurt" else ""), road_start(lane, 10.), 30 if j else 40, 30, extra, 750000+i*10+j)
        if parallel and (not dev or name != "s47-sd-calais"):
            lane = max(parallel, key=lambda l: l["length_m"])
            speed = 25 if dev else 25+5*(i%4)
            extra = ["--no-traffic", "--inject", f"lane={lane['id']};s=70;at=0;speed={speed};initial={speed}"]
            for case in ("open", "blocked"):
                if case == "blocked":
                    for station in (20, 45, 70):
                        extra.extend(["--inject", f"lane={lane['left']};s={station};at=0;speed=28;initial=28"])
                yield episode(case, road_start(lane, 15.), 50, 25, extra, 760000+i)


def plan(role):
    rows = list(runs(role))
    ROOT.mkdir(parents=True, exist_ok=True)
    path = ROOT/f"{source(role)}_traffic.json"
    with path.open("x", encoding="utf8") as f:
        json.dump(dict(runs=rows), f, indent=1)
    print(path, len(rows), Counter(r["case"] for r in rows))


def report(root, role):
    rows = json.loads((root/f"{source(role)}_traffic.json").read_text())["runs"]
    allowed = DEV if role == "dev" else TRAIN
    total, strips = Counter(), Counter()
    missing = []
    for row in rows:
        if row["strip"] not in allowed or row["rig"] not in (("single",) if role == "dev" else RIGS):
            raise ValueError(row["name"])
        folder = root/source(role)/row["name"]
        if not (folder/"metrics.json").exists():
            missing.append(row["name"])
            continue
        m = json.loads((folder/"metrics.json").read_text())
        total.update({k: m[k] for k in ("collisions", "red_violations", "acc_emergencies")})
        n = 0
        for path in folder.glob("grid-*.npz"):
            with np.load(path) as f:
                x = dict(f)
            n += len(x["paths"])
            total["nonfinite"] += sum(int((~np.isfinite(v)).sum()) for v in x.values() if v.dtype.kind == "f")
            total["traffic"] += int(x["agents"][:, :, -1, 6].any(1).sum())
            total["risk"] += int(x["risky"])
            total["candidates"] += int(x["candidates"])
            for sec in (4, 8):
                total[f"valid_{sec}s"] += int(x["wm_valid"][:, :, 2*sec-1].sum())
        if n != m["policy"]["calls"] or not n:
            missing.append(row["name"])
        strips[row["strip"]] += n
        total["scenes"] += n
    info = dict(total=total, strips=strips, missing=missing,
                traffic_fraction=total["traffic"]/max(1, total["scenes"]),
                risk_fraction=total["risk"]/max(1, total["candidates"]))
    (root/f"{source(role)}-stats.json").write_text(json.dumps(info, indent=1))
    print(info, flush=True)
    if missing or total["nonfinite"]:
        raise ValueError("Incomplete or nonfinite collection")


def cache_data(root, role):
    import torch
    from .v3_stage3_train import FeatureCache, pack_traffic
    dest = root/"cache"/role
    dest.mkdir(parents=True, exist_ok=True)
    cache = FeatureCache(40 if role.startswith("dagger") else 24, traffic=True)
    count = 0
    with torch.inference_mode():
        for row in json.loads((root/f"{source(role)}_traffic.json").read_text())["runs"]:
            for src in sorted((root/source(role)/row["name"]).glob("grid-*.npz")):
                path = dest/(src.parent.name+"-"+src.name)
                if path.exists():
                    continue
                data = pack_traffic(src, cache)
                del data["candidates"], data["risky"]
                if not np.isfinite(data["features"]).all() or not np.isfinite(data["short"]).all():
                    raise ArithmeticError(src)
                with path.with_suffix(".tmp").open("wb") as f:
                    np.savez_compressed(f, **data)
                path.with_suffix(".tmp").replace(path)
                count += len(data["paths"])
                if count % 4096 < len(data["paths"]):
                    print(role, count, flush=True)
    print(role, "cached", count, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=("train", "dev", "dagger1", "dagger2"))
    parser.add_argument("--report", action="store_true")
    parser.add_argument("--cache", action="store_true")
    args = parser.parse_args()
    if args.report:
        report(ROOT, args.role)
    if args.cache:
        cache_data(ROOT, args.role)
    if not (args.report or args.cache):
        plan(args.role)

