"""기존 교통 장면의 통계와 특징 캐시를 계산한다."""
import argparse
from collections import Counter
import json

import numpy as np

from .splits import DEV, LEARN, TRAIN

RIGS = ("solo", "single", "double")

ROOT = LEARN / "runs/v3-stage3-v2"
DEV_RUN = "dev-v2"


def source(role):
    return DEV_RUN if role == "dev" else role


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
        parser.error("choose --report or --cache")

