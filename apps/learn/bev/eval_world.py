"""Measure the future occupancy head against the real future of held-out game recordings.

    .venv-cuda/Scripts/python -m bev.eval_world baselines --run runs/bev/wm/a1 [--jobs 6]
    .venv-cuda/Scripts/python -m bev.eval_world model --run runs/bev/wm/a1 [--checkpoint best.pt]
    .venv-cuda/Scripts/python -m bev.eval_world report --run runs/bev/wm/a1

The held-out recordings are the run's (config.json val_names). Measures (bev/occupancy.py), per
future frame, on the target's "all vehicles" plane and the known cells: IoU and the cells inside the
ego's actual 6 s path band that were occupied, missed and falsely occupied.

baselines  CPU only (it may run beside the game): per sample the situation tags, the corridor and
           the counts of constant_velocity, line (the ego stack's turn predictor) and current;
           <run>/eval/<recording>.baselines.npz
model      the checkpoint on the GPU (CPU while the game runs or with --device cpu): the threshold
           on the predicted probability that gives the best mean IoU over the report horizons on
           --calib samples of the training recordings, then the counts on the held-out ones at that
           threshold; <run>/eval/<recording>.model.npz and <run>/eval/threshold.json
report     <run>/eval/report.json and report.md
"""
import argparse
import json
import multiprocessing
import os
import pathlib
import sys
import time

import numpy as np

from bev import cache
from bev import grid as G
from bev import occupancy as O

BASELINES = ("constant_velocity", "line", "current")
COUNTS = ("inter", "union", "corr_occ", "corr_miss", "corr_false", "new_inter", "new_union")
THRESHOLDS = (0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8)


def _below_normal():
    if os.name == "nt":
        import ctypes
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)


_readers = {}


def _baseline_job(args):
    folder, k, line = args
    if folder not in _readers:
        _readers[folder] = cache.Reader(folder)
    inputs, target, known = _readers[folder][k]
    sample = json.loads(line)
    if target is None:
        return k, None
    corridor = O.corridor_mask(sample)
    truth = target[:, 0]
    fresh = (known > 0.5) & ~O.occupied_now(inputs)
    out = {"tags": np.array([s in O.situations(sample, inputs) for s in O.SITUATIONS]),
           "corridor": np.packbits(corridor)}
    for name in BASELINES:
        pred = O.PREDICTORS[name](sample)[:, 0]
        inter, union = O.iou_counts(pred, truth, known)
        occ, miss, false = O.corridor_counts(pred, truth, known, corridor)
        new_inter, new_union = O.iou_counts(pred, truth, fresh)
        out[name] = np.stack([inter, union, occ, miss, false, new_inter, new_union]).astype(np.int32)
    return k, out


def baselines(run, root, jobs):
    cfg = json.loads((run / "config.json").read_text(encoding="utf-8"))
    out_dir = run / "eval"
    out_dir.mkdir(exist_ok=True)
    for name in cfg["val_names"]:
        dst = out_dir / f"{name}.baselines.npz"
        if dst.exists():
            print(f"{name}: baselines exist", flush=True)
            continue
        folder = str(pathlib.Path(root) / name)
        t0 = time.time()
        with open(pathlib.Path(folder) / "samples.jsonl", encoding="utf-8") as f:
            lines = f.readlines()
        res = {}
        with multiprocessing.Pool(jobs, initializer=_below_normal) as pool:
            for k, r in pool.imap_unordered(_baseline_job, [(folder, k, line) for k, line in enumerate(lines)], chunksize=8):
                if r is not None:
                    res[k] = r
        ks = np.array(sorted(res))
        arrays = {"index": ks, "tags": np.stack([res[k]["tags"] for k in ks]),
                  "corridor": np.stack([res[k]["corridor"] for k in ks])}
        for b in BASELINES:
            arrays[b] = np.stack([res[k][b] for k in ks])
        np.savez_compressed(dst, **arrays)
        print(f"{name}: {len(ks)} samples, baselines in {time.time() - t0:.0f} s", flush=True)


def _model_counts(model, folder, index, device, thresholds, corridor_bits=None, batch=12):
    """Counts [T, N, len(COUNTS), S] of the model at each threshold (corridor counts 0 without corridor_bits)."""
    import torch
    reader = cache.Reader(folder)
    out = np.zeros((len(thresholds), len(index), len(COUNTS), G.FUTURE_STEPS), np.int64)
    thr = torch.tensor(thresholds, device=device).view(-1, 1, 1, 1, 1)
    for b0 in range(0, len(index), batch):
        ks = index[b0:b0 + batch]
        recs = [reader[int(k)] for k in ks]
        x = torch.from_numpy(np.stack([r[0] for r in recs])).to(device)
        truth = torch.from_numpy(np.stack([r[1][:, 0] for r in recs]) > 0.5).to(device)
        known = torch.from_numpy(np.stack([r[2] for r in recs]) > 0.5).to(device)
        now = torch.from_numpy(np.stack([O.occupied_now(r[0]) for r in recs])).to(device)
        with torch.no_grad(), torch.autocast(device.type, dtype=torch.bfloat16, enabled=device.type == "cuda"):
            occ, _ = model(x)
        p = torch.sigmoid(occ[:, :, 0].float())[None] > thr
        t, m = truth[None], known[None]
        out[:, b0:b0 + len(ks), 0] = (p & t & m).sum((-2, -1)).cpu().numpy()
        out[:, b0:b0 + len(ks), 1] = ((p | t) & m).sum((-2, -1)).cpu().numpy()
        fresh = m & ~now[None, :, None]
        out[:, b0:b0 + len(ks), 5] = (p & t & fresh).sum((-2, -1)).cpu().numpy()
        out[:, b0:b0 + len(ks), 6] = ((p | t) & fresh).sum((-2, -1)).cpu().numpy()
        if corridor_bits is not None:
            cor = np.unpackbits(corridor_bits[b0:b0 + len(ks)], axis=1, count=G.ROWS * G.COLS)
            c = torch.from_numpy(cor.reshape(-1, 1, G.ROWS, G.COLS).astype(bool)).to(device)[None] & m
            out[:, b0:b0 + len(ks), 2] = (t & c).sum((-2, -1)).cpu().numpy()
            out[:, b0:b0 + len(ks), 3] = (t & ~p & c).sum((-2, -1)).cpu().numpy()
            out[:, b0:b0 + len(ks), 4] = (p & ~t & c).sum((-2, -1)).cpu().numpy()
    reader.file.close()
    return out


def _iou(c, steps, at=0):
    return [float(c[..., at, k].sum() / max(1, c[..., at + 1, k].sum())) for k in steps]


def model_stage(run, root, checkpoint, device_name, calib, seed):
    import torch
    from bev.train_world import game_running, load_model
    from devices import describe, pick
    if device_name == "auto" and game_running():
        device_name = "cpu"
        print("the game is running: the model runs on the CPU", flush=True)
    device = pick(device_name)
    model, state = load_model(run / checkpoint, device)
    cfg = state["config"]
    out_dir = run / "eval"
    out_dir.mkdir(exist_ok=True)
    steps = [O.horizon_index(h) for h in O.HORIZONS_S]
    t0 = time.time()
    rng = np.random.default_rng(seed)
    pool = []
    for name in cfg["train"]:
        n = len(np.load(pathlib.Path(root) / name / "bev_cache" / "offsets.npy")) - 1
        pool += [(name, k) for k in range(n)]
    pick_ = rng.choice(len(pool), size=min(calib, len(pool)), replace=False)
    by_drive = {}
    for i in pick_:
        by_drive.setdefault(pool[i][0], []).append(pool[i][1])
    total = np.zeros((len(THRESHOLDS), 0, len(COUNTS), G.FUTURE_STEPS), np.int64)
    for name, ks in by_drive.items():
        c = _model_counts(model, str(pathlib.Path(root) / name), np.array(sorted(ks)), device, THRESHOLDS)
        total = np.concatenate([total, c], 1)
    mean_iou = [float(np.mean(_iou(total[t], steps))) for t in range(len(THRESHOLDS))]
    best = int(np.argmax(mean_iou))
    threshold = THRESHOLDS[best]
    (out_dir / "threshold.json").write_text(json.dumps({"checkpoint": checkpoint, "calib_samples": int(total.shape[1]),
                                                        "thresholds": THRESHOLDS, "mean_iou": mean_iou,
                                                        "threshold": threshold}, indent=1), encoding="utf-8")
    print(f"threshold {threshold} (mean IoU over {O.HORIZONS_S} s on {total.shape[1]} training samples: "
          + ", ".join(f"{t}: {v:.3f}" for t, v in zip(THRESHOLDS, mean_iou)) + f"), {time.time() - t0:.0f} s", flush=True)
    for name in cfg["val_names"]:
        base = np.load(out_dir / f"{name}.baselines.npz")
        t1 = time.time()
        if device.type == "cuda":
            torch.cuda.reset_peak_memory_stats(device)
        every = _model_counts(model, str(pathlib.Path(root) / name), base["index"], device, THRESHOLDS, base["corridor"])
        c = every[THRESHOLDS.index(threshold)]
        dt = time.time() - t1
        np.savez_compressed(out_dir / f"{name}.model.npz", index=base["index"], counts=c, threshold=threshold, every=every,
                            seconds=dt, device=describe(device),
                            peak_mib=torch.cuda.max_memory_allocated(device) / 2**20 if device.type == "cuda" else 0)
        print(f"{name}: model on {len(c)} samples in {dt:.0f} s ({1000 * dt / max(1, len(c)):.1f} ms/sample)", flush=True)


def report(run):
    cfg = json.loads((run / "config.json").read_text(encoding="utf-8"))
    out_dir = run / "eval"
    steps = [O.horizon_index(h) for h in O.HORIZONS_S]
    methods = {"model": []}
    for b in BASELINES:
        methods[b] = []
    tags, every = [], []
    for name in cfg["val_names"]:
        base = np.load(out_dir / f"{name}.baselines.npz")
        mod = np.load(out_dir / f"{name}.model.npz")
        assert (base["index"] == mod["index"]).all()
        methods["model"].append(mod["counts"])
        if "every" in mod.files:
            every.append(mod["every"])
        for b in BASELINES:
            methods[b].append(base[b])
        tags.append(base["tags"])
    methods = {k: np.concatenate(v) for k, v in methods.items()}
    tags = np.concatenate(tags)
    groups = {"all": np.ones(len(tags), bool)}
    for i, s in enumerate(O.SITUATIONS):
        groups[s] = tags[:, i]
    groups["none of these"] = ~tags.any(1)

    def summary(c):
        return {"iou": _iou(c, steps), "new_iou": _iou(c, steps, 5),
                "corridor_occupied": [int(c[:, 2, k].sum()) for k in steps],
                "miss_rate": [float(c[:, 3, k].sum() / c[:, 2, k].sum()) if c[:, 2, k].sum() else None for k in steps],
                "false_per_sample": [float(c[:, 4, k].sum() / max(1, len(c))) for k in steps]}

    res = {"val": cfg["val_names"], "horizons_s": O.HORIZONS_S, "groups": {}}
    for g, sel in groups.items():
        res["groups"][g] = {"samples": int(sel.sum()), **{m: summary(c[sel]) for m, c in methods.items()}}
    a = res["groups"]["all"]
    beats = {}
    for b in ("constant_velocity", "line"):
        beats[b] = {"iou": all(a["model"]["iou"][i] > a[b]["iou"][i] for i in range(len(steps))),
                    "miss": all(a["model"]["miss_rate"][i] <= a[b]["miss_rate"][i] for i in range(len(steps))
                                if a[b]["miss_rate"][i] is not None)}
    res["model_beats"] = beats
    res["go"] = all(v["iou"] and v["miss"] for v in beats.values())
    (out_dir / "report.json").write_text(json.dumps(res, indent=1), encoding="utf-8")

    hs = " | ".join(f"{h:g} s" for h in O.HORIZONS_S)
    lines = [f"Held-out recordings: {', '.join(cfg['val_names'])}; {a['samples']} samples.", ""]
    for g, r in res["groups"].items():
        lines += [f"### {g} ({r['samples']} samples)", "", f"| method | measure | {hs} |", "|---|---|" + "---:|" * len(steps)]
        for m in ("model",) + BASELINES:
            lines.append(f"| {m} | IoU | " + " | ".join(f"{v:.3f}" for v in r[m]["iou"]) + " |")
            lines.append(f"| {m} | new IoU | " + " | ".join(f"{v:.3f}" for v in r[m]["new_iou"]) + " |")
            lines.append(f"| {m} | corridor missed | " + " | ".join("-" if v is None else f"{v:.1%}" for v in r[m]["miss_rate"]) + " |")
            lines.append(f"| {m} | corridor false cells/sample | " + " | ".join(f"{v:.1f}" for v in r[m]["false_per_sample"]) + " |")
        lines.append(f"| truth | corridor occupied cells | " + " | ".join(str(v) for v in r["model"]["corridor_occupied"]) + " |")
        lines.append("")
    if len(every) == len(cfg["val_names"]):
        e = np.concatenate(every, 1)
        cv = res["groups"]["all"]["constant_velocity"]
        lines += ["### model at every threshold (all; not used to choose it: the threshold comes from training samples)", "",
                  f"| threshold | IoU {hs} | corridor missed {hs} | corridor false cells/sample {hs} |", "|---|---|---|---|"]
        for t, thr in enumerate(THRESHOLDS):
            r = summary(e[t])
            lines.append(f"| {thr} | " + " ".join(f"{v:.3f}" for v in r["iou"]) + " | "
                         + " ".join("-" if v is None else f"{v:.1%}" for v in r["miss_rate"]) + " | "
                         + " ".join(f"{v:.1f}" for v in r["false_per_sample"]) + " |")
        lines.append(f"| constant_velocity | " + " ".join(f"{v:.3f}" for v in cv["iou"]) + " | "
                     + " ".join("-" if v is None else f"{v:.1%}" for v in cv["miss_rate"]) + " | "
                     + " ".join(f"{v:.1f}" for v in cv["false_per_sample"]) + " |")
        lines.append("")
    lines.append(f"Model beats (IoU at every horizon / corridor misses at every horizon): {json.dumps(beats)}; go: {res['go']}")
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=("baselines", "model", "report"))
    ap.add_argument("--run", required=True)
    ap.add_argument("--root", default=str(pathlib.Path(__file__).resolve().parent.parent / "runs" / "bev" / "game"))
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--checkpoint", default="best.pt")
    ap.add_argument("--device", default="auto", choices=("auto", "cuda", "cpu"))
    ap.add_argument("--calib", type=int, default=600)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)
    run = pathlib.Path(args.run)
    if args.stage == "baselines":
        baselines(run, args.root, args.jobs)
    elif args.stage == "model":
        model_stage(run, args.root, args.checkpoint, args.device, args.calib, args.seed)
    else:
        report(run)
    return 0


if __name__ == "__main__":
    sys.exit(main())
