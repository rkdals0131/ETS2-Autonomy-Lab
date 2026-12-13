"""Train and measure the per-vehicle trajectory forecaster (bev/agent_net.py) on the C7 v3 game scenes.

    .venv-cuda/Scripts/python -m bev.train_agents tensorize [--jobs 6]
    .venv-cuda/Scripts/python -m bev.train_agents train --run runs/bev/agents/k6 [--epochs 40] [--resume]
    .venv-cuda/Scripts/python -m bev.train_agents baselines --run runs/bev/agents/k6
    .venv-cuda/Scripts/python -m bev.train_agents eval --run runs/bev/agents/k6
    .venv-cuda/Scripts/python -m bev.train_agents report --run runs/bev/agents/k6
    .venv-cuda/Scripts/python -m bev.train_agents export --run runs/bev/agents/k6 [--out onnx]

tensorize  every recording's samples.jsonl with objects_future -> <tensors>/<recording>.npz (CPU, may
           run beside the game); the `line` predictor's per-agent minimum ADE / FDE is computed here
train      whole recordings held out (--val); config.json, train.log,
           metrics.jsonl, last.pt, best.pt (best validation --select: loss, min_ade or min_fde). The
           loss settings (--w-cls, --cls-temp, --label-smoothing, --moving-weight, --moving-m; see
           bev/agent_net.py) apply to the validation loss too. The game comes first: the run does not
           start on the GPU while eurotrucks2.exe runs and saves last.pt and exits with code 3 when it
           appears (--device cpu runs beside it)
eval       on the held-out recordings: per-agent minADE_K / minFDE_K / miss rate (FDE > 2 m) of the
           model, of its most probable mode, of constant velocity and of `line`; then the K
           trajectories rasterised (bev/agents.rasterize_modes) onto the C10 target grid and counted
           on the same cells as the baselines (IoU, new IoU, corridor occupied / missed / false) for every
           threshold in THRESHOLDS. The raster threshold of each future step comes from --calib
           training samples (pick_thresholds, --threshold-rule): new_iou (default) takes each step's
           best new IoU, iou each step's best IoU, mean_iou one threshold for every step (the best
           mean IoU over the report horizons). The baselines' counts, situation tags and corridor
           come from <baselines>/<recording>.baselines.npz, so the cells and
           samples are the same. --calib-only redoes only <run>/<eval-dir>/threshold.json.
report     <run>/<eval-dir>/report.json and report.md, the model counted at each step's threshold;
           go = the model's corridor miss rate is below `line`'s and its new IoU above `line`'s at
           every report horizon.
export     <run>/<out>/<run name>.onnx and parity.json, exit code 1 unless onnxruntime matches torch
           on held-out samples (bev/agents_onnx.py)
"""
import argparse
import json
import math
import multiprocessing
import os
import pathlib
import sys
import time

import numpy as np

from bev import agents as AG
from bev import cache
from bev import grid as G
from bev import occupancy as O
from mppi.gpu_guard import game_running

BASELINES = ("constant_velocity", "line", "current")
COUNTS = ("inter", "union", "corr_occ", "corr_miss", "corr_false", "new_inter", "new_union")

HERE = pathlib.Path(__file__).resolve().parent
GAME_ROOT = HERE.parent / "runs" / "bev" / "game"
TENSORS = HERE.parent / "runs" / "bev" / "agents" / "tensors"
VAL_DEFAULT = ("20261207-021022-6a40681f", "20261207-213520-df755633")
THRESHOLDS = (0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7)
THRESHOLD_RULES = ("new_iou", "iou", "mean_iou")
SELECT = ("loss", "min_ade", "min_fde")
CHUNK_LINES = 400
YIELD_EXIT = 3
FLOAT16 = ("m_pts", "m_attr")


def _below_normal():
    if os.name == "nt":
        import ctypes
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)


def lr_at(step, total, base, warmup):
    if step < warmup:
        return base * (step + 1) / warmup
    return base * 0.5 * (1 + math.cos(math.pi * min(1.0, (step - warmup) / max(1, total - warmup))))

# ---- tensorize ------------------------------------------------------------------------------------
def _tensorize_job(args):
    path, start, stop = args
    rows, stats = [], {"agents_dropped": 0, "map_dropped": 0, "samples": 0, "samples_map_cut": 0, "max_map": 0, "max_agents": 0}
    with open(path, encoding="utf-8") as f:
        for k, line in enumerate(f):
            if k < start:
                continue
            if k >= stop:
                break
            d = json.loads(line)
            if "objects_future" not in d:
                continue
            arr, s = AG.tensorize(d)
            arr["index"] = k
            rows.append(arr)
            stats["samples"] += 1
            stats["agents_dropped"] += s["agents_dropped"]
            stats["map_dropped"] += s["map_dropped"]
            stats["samples_map_cut"] += int(s["map_dropped"] > 0)
            stats["max_map"] = max(stats["max_map"], s["map_tokens"])
            stats["max_agents"] = max(stats["max_agents"], s["agents"])
    return path, start, rows, stats


def tensorize(root, out, names, jobs, force=False):
    out.mkdir(parents=True, exist_ok=True)
    work, todo = [], []
    for name in names:
        dst = out / f"{name}.npz"
        if dst.exists() and not force:
            print(f"{name}: tensors exist", flush=True)
            continue
        path = str(pathlib.Path(root) / name / "samples.jsonl")
        with open(path, encoding="utf-8") as f:
            n = sum(1 for _ in f)
        todo.append(name)
        work += [(path, s, min(n, s + CHUNK_LINES)) for s in range(0, n, CHUNK_LINES)]
    if not work:
        return
    t0 = time.time()
    parts = {}
    with multiprocessing.Pool(max(1, jobs), initializer=_below_normal) as pool:
        for path, start, rows, stats in pool.imap_unordered(_tensorize_job, work):
            parts.setdefault(pathlib.Path(path).parent.name, []).append((start, rows, stats))
    for name in todo:
        chunks = sorted(parts.get(name, []), key=lambda c: c[0])
        rows = [r for _, rs, _ in chunks for r in rs]
        stats = {}
        for _, _, s in chunks:
            for k, v in s.items():
                stats[k] = max(stats.get(k, 0), v) if k.startswith("max") else stats.get(k, 0) + v
        arrays = {k: np.stack([r[k] for r in rows]) for k in rows[0]}
        for k in FLOAT16:
            arrays[k] = arrays[k].astype(np.float16)
        np.savez_compressed(out / f"{name}.npz", **arrays)
        (out / f"{name}.json").write_text(json.dumps(dict(stats, a_max=AG.A_MAX, m_max=AG.M_MAX), indent=1), encoding="utf-8")
        print(f"{name}: {stats['samples']} samples; agents cut {stats['agents_dropped']} (max {stats['max_agents']}), "
              f"samples with map tokens cut {stats['samples_map_cut']} (max {stats['max_map']} tokens)", flush=True)
    print(f"tensorized in {time.time() - t0:.0f} s", flush=True)


def load_tensors(out, names, every=1, limit=0):
    """Concatenated arrays of some recordings plus 'drive' (position in names); every / limit thin
    each recording (every k-th sample, then the first limit of those)."""
    acc = {}
    for d, name in enumerate(names):
        z = np.load(pathlib.Path(out) / f"{name}.npz")
        sel = np.arange(len(z["index"]))[::max(1, every)]
        if limit:
            sel = sel[:limit]
        for k in z.files:
            acc.setdefault(k, []).append(z[k][sel])
        acc.setdefault("drive", []).append(np.full(len(sel), d, np.int32))
    return {k: np.concatenate(v) for k, v in acc.items()}


# ---- train ----------------------------------------------------------------------------------------
def _batch(data, idx, device):
    import torch
    from bev.agent_net import INPUTS
    out = {}
    for k in INPUTS + ("a_box", "fut", "fmask"):
        t = torch.from_numpy(np.ascontiguousarray(data[k][idx]))
        out[k] = (t.float() if t.dtype == torch.float16 else t).to(device, non_blocking=True)
    return out


def predict(net, data, device, amp_dtype, batch=64):
    """traj [N, A, K, T, 2] float32 and mode probabilities [N, A, K] of every sample."""
    import torch
    from bev.agent_net import INPUTS
    net.eval()
    trajs, probs = [], []
    with torch.no_grad():
        for b0 in range(0, len(data["index"]), batch):
            b = _batch(data, np.arange(b0, min(len(data["index"]), b0 + batch)), device)
            with torch.autocast(device.type, dtype=amp_dtype or torch.float32, enabled=amp_dtype is not None):
                traj, logits = net(*[b[k] for k in INPUTS])
            trajs.append(traj.float().cpu().numpy())
            probs.append(torch.softmax(logits.float(), -1).cpu().numpy())
    net.train()
    return np.concatenate(trajs), np.concatenate(probs)


def loss_settings(cfg):
    """The loss keywords of a run's settings (argparse names with '_'; absent keys: the defaults)."""
    return {"w_cls": cfg.get("w_cls", 1.0), "cls_temp": cfg.get("cls_temp", 0.0), "smoothing": cfg.get("label_smoothing", 0.0),
            "moving_weight": cfg.get("moving_weight", 1.0), "moving_m": cfg.get("moving_m", AG.MISS_M)}


def batch_loss(traj, logits, b, s):
    """loss_fn of a batch with the settings s (loss_settings). Returns (loss, parts, target mask, weights)."""
    from bev.agent_net import agent_weights, loss_fn, target_mask
    tm = target_mask(b["a_box"], b["a_mask"], b["fmask"])
    w = agent_weights(b["a_pose"], b["fut"], b["fmask"], tm, s["moving_weight"], s["moving_m"])
    loss, parts = loss_fn(traj.float(), logits.float(), b["fut"], b["fmask"], tm, w_cls=s["w_cls"], weight=w,
                          cls_temp=s["cls_temp"], smoothing=s["smoothing"])
    return loss, parts, tm, w


def validate(net, data, device, amp_dtype, settings, batch=64):
    """(loss, {reg, cls, min_ade, min_fde, miss}) on data; loss, reg and cls weighted like training."""
    import torch
    from bev.agent_net import INPUTS
    net.eval()
    tot, n = np.zeros(3), 0.0
    ade, fde = [], []
    with torch.no_grad():
        for b0 in range(0, len(data["index"]), batch):
            b = _batch(data, np.arange(b0, min(len(data["index"]), b0 + batch)), device)
            with torch.autocast(device.type, dtype=amp_dtype or torch.float32, enabled=amp_dtype is not None):
                traj, logits = net(*[b[k] for k in INPUTS])
            loss, (reg, cls, _), tm, w = batch_loss(traj, logits, b, settings)
            w = float(w.sum())
            tot += np.array([float(loss), float(reg), float(cls)]) * w
            n += w
            a, f = AG.displacement(traj.float().cpu().numpy(), b["fut"].cpu().numpy(), b["fmask"].cpu().numpy())
            sel = tm.cpu().numpy()
            ade.append(a[sel].min(-1))
            fde.append(f[sel].min(-1))
    net.train()
    ade, fde = np.concatenate(ade), np.concatenate(fde)
    full = np.isfinite(fde)
    tot /= max(n, 1e-9)
    return float(tot[0]), {"reg": float(tot[1]), "cls": float(tot[2]), "min_ade": float(np.nanmean(ade)),
                           "min_fde": float(fde[full].mean()) if full.any() else None,
                           "miss": float((fde[full] > AG.MISS_M).mean()) if full.any() else None}


def train(args):
    import torch
    from bev.agent_net import INPUTS, AgentForecaster, parameter_count
    from devices import describe, pick
    run = pathlib.Path(args.run)
    run.mkdir(parents=True, exist_ok=True)
    logf = open(run / "train.log", "a", encoding="utf-8")

    def log(*parts):
        line = time.strftime("%H:%M:%S ") + " ".join(str(p) for p in parts)
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()

    if args.device != "cpu" and game_running():
        log("eurotrucks2.exe is running: not starting on the GPU (--device cpu runs beside it)")
        return YIELD_EXIT
    device = pick(args.device, log)
    if device.type == "cpu":
        torch.set_num_threads(args.threads)
    amp_dtype = None
    if device.type == "cuda":
        torch.backends.cuda.matmul.allow_tf32 = not args.no_tf32
        torch.backends.cudnn.allow_tf32 = not args.no_tf32
        if not args.no_amp:
            amp_dtype = {"bf16": torch.bfloat16, "fp16": torch.float16}[args.amp_dtype]
    torch.manual_seed(args.seed)
    val_names = [v for v in args.val.split(",") if v]
    names = sorted(p.stem for p in pathlib.Path(args.tensors).glob("*.npz"))
    train_names = [n for n in names if n not in val_names]
    t0 = time.time()
    tr = load_tensors(args.tensors, train_names, args.train_every, args.train_limit)
    va = load_tensors(args.tensors, val_names, args.val_every, args.val_limit)
    log(f"device {describe(device)}, amp {args.amp_dtype if amp_dtype else 'off'}; train {len(tr['index'])} samples from "
        f"{len(train_names)} recordings, validation {len(va['index'])} from {val_names}; loaded in {time.time() - t0:.1f} s")
    net = AgentForecaster(d=args.d, layers=args.layers, heads=args.heads, modes=args.modes, neighbours=args.neighbours,
                          dropout=args.dropout).to(device)
    opt = torch.optim.AdamW(net.parameters(), lr=args.lr, weight_decay=args.wd, fused=device.type == "cuda")
    per_epoch = len(tr["index"]) // args.batch
    total = per_epoch * args.epochs
    config = {k.replace("-", "_"): v for k, v in vars(args).items()}
    config.update(train=train_names, val_names=val_names, n_train=len(tr["index"]), n_val=len(va["index"]),
                  arch=net.arch, n_params=parameter_count(net))
    state = {"epoch": 0, "batch": 0, "step": 0, "best_val": math.inf, "train_s": 0.0, "config": config, "peak_mib": 0.0}
    if args.resume and (run / "last.pt").exists():
        ck = torch.load(run / "last.pt", map_location="cpu", weights_only=False)
        net.load_state_dict(ck["model"])
        opt.load_state_dict(ck["opt"])
        state.update({k: v for k, v in ck["state"].items() if k != "config"})
        log(f"resumed at epoch {state['epoch']} batch {state['batch']}")
    (run / "config.json").write_text(json.dumps(config, indent=1), encoding="utf-8")
    log(f"AgentForecaster {net.arch}, {config['n_params'] / 1e6:.2f} M parameters; {per_epoch} batches of {args.batch} per epoch, {args.epochs} epochs")

    def save(name):
        if device.type == "cuda":
            state["peak_mib"] = max(state["peak_mib"], torch.cuda.max_memory_allocated(device) / 2**20)
        tmp = run / (name + ".tmp")
        torch.save({"model": {k: v.detach().cpu() for k, v in net.state_dict().items()}, "opt": opt.state_dict(),
                    "state": state}, tmp)
        tmp.replace(run / name)

    settings = loss_settings(config)

    def step_loss(b):
        with torch.autocast(device.type, dtype=amp_dtype or torch.float32, enabled=amp_dtype is not None):
            traj, logits = net(*[b[k] for k in INPUTS])
        loss, parts, _, _ = batch_loss(traj, logits, b, settings)
        return loss, parts

    last_check = time.time()
    net.train()
    while state["epoch"] < args.epochs:
        epoch = state["epoch"]
        g = torch.Generator().manual_seed(args.seed * 1000003 + epoch)
        order = torch.randperm(len(tr["index"]), generator=g).numpy()
        t_ep = time.time()
        sums = torch.zeros(4, dtype=torch.float64, device=device)
        n_b = 0
        while state["batch"] < per_epoch:
            idx = np.sort(order[state["batch"] * args.batch:(state["batch"] + 1) * args.batch])
            b = _batch(tr, idx, device)
            for group in opt.param_groups:
                group["lr"] = lr_at(state["step"], total, args.lr, args.warmup)
            loss, (reg, cls, ade) = step_loss(b)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            sums += torch.stack([loss.detach(), reg, cls, ade]).double()
            n_b += 1
            state["batch"] += 1
            state["step"] += 1
            if state["step"] % args.log_every == 0:
                s = (sums / n_b).tolist()
                log(f"epoch {epoch} batch {state['batch']}/{per_epoch} loss {s[0]:.4f} (reg {s[1]:.4f} cls {s[2]:.4f}) "
                    f"minADE {s[3]:.3f} m, {n_b * args.batch / (time.time() - t_ep):.1f} samples/s")
            if device.type == "cuda" and time.time() - last_check >= args.game_check_s:
                last_check = time.time()
                if game_running():
                    state["train_s"] += time.time() - t_ep
                    save("last.pt")
                    log(f"eurotrucks2.exe started: saved last.pt at epoch {epoch} batch {state['batch']}")
                    return YIELD_EXIT
        state["train_s"] += time.time() - t_ep
        val_loss, val_m = validate(net, va, device, amp_dtype, settings)
        s = (sums / max(1, n_b)).tolist()
        rec = {"epoch": epoch, "train_loss": s[0], "train_reg": s[1], "train_cls": s[2], "train_min_ade": s[3],
               "val_loss": val_loss, **{f"val_{k}": v for k, v in val_m.items()}, "train_s": round(state["train_s"], 1),
               "epoch_s": round(time.time() - t_ep, 1),
               "peak_mib": round(torch.cuda.max_memory_allocated(device) / 2**20, 1) if device.type == "cuda" else 0}
        with open(run / "metrics.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(rec) + "\n")
        log(f"epoch {epoch} done: train {s[0]:.4f} val {val_loss:.4f} (reg {val_m['reg']:.4f} cls {val_m['cls']:.4f}) "
            f"minADE {val_m['min_ade']:.3f} minFDE {val_m['min_fde']} miss {val_m['miss']} ({rec['epoch_s']} s)")
        state["epoch"] += 1
        state["batch"] = 0
        score = val_loss if args.select == "loss" else val_m[args.select]
        if score is not None and score < state["best_val"]:
            state["best_val"] = score
            save("best.pt")
            log(f"best.pt: epoch {epoch}, validation {args.select} {score:.4f}")
        save("last.pt")
    log(f"done: {state['train_s'] / 60:.1f} min of training, peak GPU {state['peak_mib']:.0f} MiB")
    return 0


def load_model(path, device):
    import torch
    from bev.agent_net import from_arch
    ck = torch.load(path, map_location="cpu", weights_only=False)
    net = from_arch(ck["state"]["config"]["arch"])
    net.load_state_dict(ck["model"])
    return net.to(device).eval(), ck["state"]


# ---- eval -----------------------------------------------------------------------------------------
GROUPS = ("all", "moving", "standing", "in_grid")


def agent_groups(data, tm):
    v = data["a_feat"][..., 12].astype(np.float32) * 10.0
    x, y = data["a_pose"][..., 0], data["a_pose"][..., 1]
    inside = (x >= G.X_MIN) & (x < G.X_MAX) & (y >= G.Y_MIN) & (y < G.Y_MAX)
    return {"all": tm, "moving": tm & (v >= O.LineSettings.stopped_mps), "standing": tm & (v < O.LineSettings.stopped_mps),
            "in_grid": tm & inside}


def agent_table(data, traj, prob):
    """Per-agent measures of the model (K modes and its most probable one), constant velocity and line."""
    tm = data["a_mask"] & (data["a_box"][..., 2] >= 0) & data["fmask"].any(-1)
    ade, fde = AG.displacement(traj, data["fut"], data["fmask"])
    top = prob.argmax(-1)[..., None]
    cv_ade, cv_fde = AG.displacement(AG.constant_velocity(data["a_pose"], data["a_feat"]), data["fut"], data["fmask"])
    methods = {"model_minK": (ade.min(-1), fde.min(-1)),
               "model_top1": (np.take_along_axis(ade, top, -1)[..., 0], np.take_along_axis(fde, top, -1)[..., 0]),
               "constant_velocity": (cv_ade[..., 0], cv_fde[..., 0]),
               "line_minH": (data["line_ade"].astype(np.float64), data["line_fde"].astype(np.float64))}
    out = {}
    for g, sel in agent_groups(data, tm).items():
        full = sel & np.isfinite(fde[..., 0])
        row = {"agents": int(sel.sum()), "agents_6s": int(full.sum())}
        for m, (a, f) in methods.items():
            ok = full & np.isfinite(f)
            row[m] = {"min_ade": float(np.nanmean(a[sel])) if sel.any() else None,
                      "min_fde": float(f[ok].mean()) if ok.any() else None,
                      "miss_2m": float((f[ok] > AG.MISS_M).mean()) if ok.any() else None}
        out[g] = row
    line_set = tm & np.isfinite(data["line_ade"])
    out["line_coverage"] = float(line_set.sum() / max(1, tm.sum()))
    return out


def threshold_counts(p, truth, known, fresh, corridor=None, thresholds=THRESHOLDS):
    """p, truth, known [S, R, C], fresh (cells known and empty now) broadcastable to them, corridor
    [R, C] or None -> int32 [len(thresholds), len(COUNTS), S] of the prediction p > threshold
    (corridor counts 0 without a corridor)."""
    out = np.zeros((len(thresholds), len(COUNTS), np.shape(p)[0]), np.int32)
    for t, thr in enumerate(thresholds):
        pred = np.asarray(p) > thr
        out[t, 0], out[t, 1] = O.iou_counts(pred, truth, known)
        if corridor is not None:
            out[t, 2], out[t, 3], out[t, 4] = O.corridor_counts(pred, truth, known, corridor)
        out[t, 5], out[t, 6] = O.iou_counts(pred, truth, fresh)
    return out


def pick_thresholds(c, rule, steps):
    """c [thresholds, N, len(COUNTS), S] -> the threshold index of every future step: 'mean_iou' one
    index for all steps (best mean IoU over steps), 'iou' / 'new_iou' each step's best IoU / new IoU,
    counts summed over the N samples; ties go to the lowest threshold."""
    n_s = c.shape[-1]
    if rule == "mean_iou":
        return [int(np.argmax([np.mean(_iou(c[t], steps)) for t in range(len(c))]))] * n_s
    at = {"iou": 0, "new_iou": 5}[rule]
    score = np.array([_iou(c[t], range(n_s), at) for t in range(len(c))])
    return [int(i) for i in score.argmax(0)]


def at_thresholds(every, idx):
    """every [thresholds, N, len(COUNTS), S], idx [S] -> [N, len(COUNTS), S]: step s counted at threshold idx[s]."""
    s = np.arange(every.shape[-1])
    return np.moveaxis(every[np.asarray(idx), :, :, s], 0, -1)


def _iou(c, steps, at=0):
    return [float(c[..., at, k].sum() / max(1, c[..., at + 1, k].sum())) for k in steps]


_readers = {}


def _scene(folder, k):
    if folder not in _readers:
        _readers[folder] = cache.Reader(folder)
    return _readers[folder][k]


def _baseline_job(args):
    folder, k, line = args
    inputs, target, known = _scene(folder, k)
    if target is None:
        return k, None
    sample = json.loads(line)
    corridor = O.corridor_mask(sample)
    fresh = (known > 0.5) & ~O.occupied_now(inputs)
    tags = O.situations(sample, inputs)
    out = {"tags": np.array([s in tags for s in O.SITUATIONS]), "corridor": np.packbits(corridor)}
    for name in BASELINES:
        pred = O.PREDICTORS[name](sample)[:, 0]
        out[name] = threshold_counts(pred, target[:, 0], known, fresh, corridor, (0.5,))[0]
    return k, out


def baselines(run, root, out_dir, jobs):
    cfg = json.loads((run / "config.json").read_text(encoding="utf-8"))
    out_dir.mkdir(parents=True, exist_ok=True)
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
        with multiprocessing.Pool(max(1, jobs), initializer=_below_normal) as pool:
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


def _count_job(args):
    folder, k, traj, prob, pose, box, valid, corridor_bits = args
    inputs, target, known = _scene(folder, k)
    p = AG.rasterize_modes(traj, prob, pose, box, valid)
    fresh = (known > 0.5) & ~O.occupied_now(inputs)
    corridor = None
    if corridor_bits is not None:
        corridor = np.unpackbits(corridor_bits, count=G.ROWS * G.COLS).reshape(G.ROWS, G.COLS).astype(bool)
    return threshold_counts(p, target[:, 0], known, fresh, corridor)


def raster_counts(root, names, data, traj, prob, jobs, corridor=None):
    """[T, N, len(COUNTS), S] for the samples of data (corridor: per sample packed bits or None)."""
    work = []
    for i in range(len(data["index"])):
        folder = str(pathlib.Path(root) / names[data["drive"][i]])
        work.append((folder, int(data["index"][i]), traj[i], prob[i], data["a_pose"][i], data["a_box"][i],
                     data["a_mask"][i], None if corridor is None else corridor[i]))
    with multiprocessing.Pool(max(1, jobs), initializer=_below_normal) as pool:
        res = pool.map(_count_job, work, chunksize=4)
    return np.stack(res, 1)


def eval_stage(args):
    import torch
    from devices import describe, pick
    run = pathlib.Path(args.run)
    out_dir = run / args.eval_dir
    out_dir.mkdir(exist_ok=True)
    name = args.device
    if name == "auto" and game_running():
        name = "cpu"
        print("the game is running: the model runs on the CPU", flush=True)
    device = pick(name)
    if device.type == "cpu":
        torch.set_num_threads(args.threads)
    amp_dtype = torch.bfloat16 if device.type == "cuda" else None
    net, state = load_model(run / args.checkpoint, device)
    cfg = state["config"]
    steps = [O.horizon_index(h) for h in O.HORIZONS_S]
    t0 = time.time()
    rng = np.random.default_rng(args.seed)
    calib = load_tensors(cfg["tensors"], cfg["train"])
    pick_ = np.sort(rng.choice(len(calib["index"]), size=min(args.calib, len(calib["index"])), replace=False))
    calib = {k: v[pick_] for k, v in calib.items()}
    traj, prob = predict(net, calib, device, amp_dtype)
    c = raster_counts(args.root, cfg["train"], calib, traj, prob, args.jobs)
    mean_iou = [float(np.mean(_iou(c[t], steps))) for t in range(len(THRESHOLDS))]
    idx = pick_thresholds(c, args.threshold_rule, steps)
    threshold = [THRESHOLDS[i] for i in idx]
    all_steps = range(c.shape[-1])
    (out_dir / "threshold.json").write_text(json.dumps({
        "checkpoint": args.checkpoint, "calib_samples": int(len(pick_)), "rule": args.threshold_rule, "thresholds": THRESHOLDS,
        "mean_iou": mean_iou, "calib_iou": [_iou(c[t], all_steps) for t in range(len(THRESHOLDS))],
        "calib_new_iou": [_iou(c[t], all_steps, 5) for t in range(len(THRESHOLDS))], "threshold_per_step": threshold},
        indent=1), encoding="utf-8")
    print(f"thresholds ({args.threshold_rule} on {len(pick_)} training samples) at "
          + ", ".join(f"{h:g} s: {threshold[k]}" for h, k in zip(O.HORIZONS_S, steps)) + f"; {time.time() - t0:.0f} s", flush=True)
    if args.calib_only:
        return
    for d, vname in enumerate(cfg["val_names"]):
        base = np.load(args.baselines / f"{vname}.baselines.npz")
        data = load_tensors(cfg["tensors"], [vname])
        pos = {int(k): i for i, k in enumerate(data["index"])}
        keep = np.array([i for i, k in enumerate(base["index"]) if int(k) in pos])[::max(1, args.every)]
        if args.limit:
            keep = keep[:args.limit]
        data = {k: v[[pos[int(base["index"][i])] for i in keep]] for k, v in data.items()}
        t1 = time.time()
        traj, prob = predict(net, data, device, amp_dtype)
        t_model = time.time() - t1
        every = raster_counts(args.root, [vname], data, traj, prob, args.jobs, base["corridor"][keep])
        np.savez_compressed(out_dir / f"{vname}.agents.npz", base_rows=keep, index=data["index"], traj=traj.astype(np.float16),
                            prob=prob.astype(np.float16), every=every, threshold=threshold)
        print(f"{vname}: {len(keep)} samples; model {1000 * t_model / max(1, len(keep)):.1f} ms/sample on {describe(device)}, "
              f"raster and counts {time.time() - t1 - t_model:.0f} s", flush=True)


def report(args):
    run = pathlib.Path(args.run)
    out_dir = run / args.eval_dir
    cfg = json.loads((run / "config.json").read_text(encoding="utf-8"))
    thr = json.loads((out_dir / "threshold.json").read_text(encoding="utf-8"))
    per_step = thr.get("threshold_per_step") or [thr["threshold"]] * G.FUTURE_STEPS
    ti = [THRESHOLDS.index(t) for t in per_step]
    steps = [O.horizon_index(h) for h in O.HORIZONS_S]
    threshold = [per_step[k] for k in steps]
    methods = {"model": []}
    for b in BASELINES:
        methods[b] = []
    tags, every, datas, trajs, probs = [], [], [], [], []
    for vname in cfg["val_names"]:
        base = np.load(args.baselines / f"{vname}.baselines.npz")
        mod = np.load(out_dir / f"{vname}.agents.npz")
        rows = mod["base_rows"]
        methods["model"].append(at_thresholds(mod["every"], ti))
        every.append(mod["every"])
        for b in BASELINES:
            methods[b].append(base[b][rows])
        tags.append(base["tags"][rows])
        data = load_tensors(cfg["tensors"], [vname])
        pos = {int(k): i for i, k in enumerate(data["index"])}
        datas.append({k: v[[pos[int(k)] for k in mod["index"]]] for k, v in data.items()})
        trajs.append(mod["traj"].astype(np.float32))
        probs.append(mod["prob"].astype(np.float32))
    methods = {k: np.concatenate(v) for k, v in methods.items()}
    tags = np.concatenate(tags)
    data = {k: np.concatenate([d[k] for d in datas]) for k in datas[0]}
    agents = agent_table(data, np.concatenate(trajs), np.concatenate(probs))

    groups = {"all": np.ones(len(tags), bool)}
    for i, s in enumerate(O.SITUATIONS):
        groups[s] = tags[:, i]
    groups["none of these"] = ~tags.any(1)

    def summary(c):
        return {"iou": _iou(c, steps), "new_iou": _iou(c, steps, 5),
                "corridor_occupied": [int(c[:, 2, k].sum()) for k in steps],
                "miss_rate": [float(c[:, 3, k].sum() / c[:, 2, k].sum()) if c[:, 2, k].sum() else None for k in steps],
                "false_per_sample": [float(c[:, 4, k].sum() / max(1, len(c))) for k in steps]}

    res = {"val": cfg["val_names"], "threshold_rule": thr.get("rule", "mean_iou"), "threshold": threshold,
           "horizons_s": O.HORIZONS_S, "agents": agents, "groups": {}}
    for g, sel in groups.items():
        res["groups"][g] = {"samples": int(sel.sum()), **{m: summary(c[sel]) for m, c in methods.items()}}
    a = res["groups"]["all"]
    beats = {"miss": all(a["model"]["miss_rate"][i] < a["line"]["miss_rate"][i] for i in range(len(steps))
                         if a["line"]["miss_rate"][i] is not None),
             "new_iou": all(a["model"]["new_iou"][i] > a["line"]["new_iou"][i] for i in range(len(steps)))}
    res["model_beats_line"] = beats
    res["go"] = beats["miss"] and beats["new_iou"]
    (out_dir / "report.json").write_text(json.dumps(res, indent=1), encoding="utf-8")

    hs = " | ".join(f"{h:g} s" for h in O.HORIZONS_S)
    lines = [f"Held-out recordings: {', '.join(cfg['val_names'])}; {a['samples']} samples; raster threshold "
             f"({res['threshold_rule']} on training samples) " + ", ".join(f"{h:g} s: {t}" for h, t in zip(O.HORIZONS_S, threshold)) + ".", "",
             "### per agent (minimum over the K modes / the most probable mode / one / the `line` hypotheses)", "",
             "| agents | method | minADE m | minFDE 6 s m | miss (FDE > 2 m) |", "|---|---|---:|---:|---:|"]
    fmt = lambda v, f: "-" if v is None else f.format(v)
    for g in GROUPS:
        r = agents[g]
        for m in ("model_minK", "model_top1", "constant_velocity", "line_minH"):
            lines.append(f"| {g} ({r['agents']}, {r['agents_6s']} to 6 s) | {m} | {fmt(r[m]['min_ade'], '{:.2f}')} | "
                         f"{fmt(r[m]['min_fde'], '{:.2f}')} | {fmt(r[m]['miss_2m'], '{:.1%}')} |")
    lines += ["", f"`line` has hypotheses for {agents['line_coverage']:.1%} of the agents (the rest: none, e.g. kind 9).", ""]
    for g, r in res["groups"].items():
        lines += [f"### {g} ({r['samples']} samples)", "", f"| method | measure | {hs} |", "|---|---|" + "---:|" * len(steps)]
        for m in ("model",) + BASELINES:
            lines.append(f"| {m} | IoU | " + " | ".join(f"{v:.3f}" for v in r[m]["iou"]) + " |")
            lines.append(f"| {m} | new IoU | " + " | ".join(f"{v:.3f}" for v in r[m]["new_iou"]) + " |")
            lines.append(f"| {m} | corridor missed | " + " | ".join("-" if v is None else f"{v:.1%}" for v in r[m]["miss_rate"]) + " |")
            lines.append(f"| {m} | corridor false cells/sample | " + " | ".join(f"{v:.1f}" for v in r[m]["false_per_sample"]) + " |")
        lines.append("| truth | corridor occupied cells | " + " | ".join(str(v) for v in r["model"]["corridor_occupied"]) + " |")
        lines.append("")
    e = np.concatenate(every, 1)
    hz = " ".join(f"{h:g}" for h in O.HORIZONS_S) + " s"
    lines += ["### model at every threshold (all; the threshold comes from training samples)", "",
              f"| threshold | IoU {hz} | new IoU {hz} | corridor missed {hz} | corridor false cells/sample {hz} |", "|---|---|---|---|---|"]
    for t, thr in enumerate(THRESHOLDS):
        r = summary(e[t])
        lines.append(f"| {thr} | " + " ".join(f"{v:.3f}" for v in r["iou"]) + " | " + " ".join(f"{v:.3f}" for v in r["new_iou"]) + " | "
                     + " ".join("-" if v is None else f"{v:.1%}" for v in r["miss_rate"]) + " | "
                     + " ".join(f"{v:.1f}" for v in r["false_per_sample"]) + " |")
    lines += ["", f"Model beats `line` (corridor misses / new IoU at every horizon): {json.dumps(beats)}; go: {res['go']}"]
    (out_dir / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=("tensorize", "train", "baselines", "eval", "report", "export"))
    ap.add_argument("--run")
    ap.add_argument("--root", default=str(GAME_ROOT), help="folders with samples.jsonl and bev_cache")
    ap.add_argument("--tensors", default=str(TENSORS))
    ap.add_argument("--names", default="", help="tensorize: recordings, comma separated (default: every one under --root)")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--val", default=",".join(VAL_DEFAULT))
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--lr", type=float, default=5e-4)
    ap.add_argument("--wd", type=float, default=1e-4)
    ap.add_argument("--warmup", type=int, default=300)
    ap.add_argument("--d", type=int, default=128)
    ap.add_argument("--layers", type=int, default=3)
    ap.add_argument("--heads", type=int, default=4)
    ap.add_argument("--modes", type=int, default=6)
    ap.add_argument("--neighbours", type=int, default=32)
    ap.add_argument("--w-cls", type=float, default=1.0)
    ap.add_argument("--dropout", type=float, default=0.0, help="RelAttn attention / FFN update dropout")
    ap.add_argument("--cls-temp", type=float, default=0.0, help="m; > 0: mode target softmax(-ADE / cls-temp) instead of the winner")
    ap.add_argument("--label-smoothing", type=float, default=0.0)
    ap.add_argument("--moving-weight", type=float, default=1.0, help="loss weight of agents whose truth gets --moving-m from where they are")
    ap.add_argument("--moving-m", type=float, default=AG.MISS_M)
    ap.add_argument("--select", default="loss", choices=SELECT, help="validation measure of best.pt")
    ap.add_argument("--train-every", type=int, default=1)
    ap.add_argument("--train-limit", type=int, default=0, help="per recording, after --train-every (smoke runs)")
    ap.add_argument("--val-every", type=int, default=1)
    ap.add_argument("--val-limit", type=int, default=0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-amp", action="store_true")
    ap.add_argument("--amp-dtype", default="bf16", choices=("bf16",), help="autocast type on CUDA (no GradScaler)")
    ap.add_argument("--no-tf32", action="store_true")
    ap.add_argument("--threads", type=int, default=4, help="CPU threads when the device is the CPU")
    ap.add_argument("--log-every", type=int, default=50)
    ap.add_argument("--game-check-s", type=float, default=20.0)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--device", default="auto", choices=("auto", "cuda", "cpu"))
    ap.add_argument("--checkpoint", default="best.pt")
    ap.add_argument("--baselines", type=pathlib.Path, help="recording baselines, defaults to <run>/<eval-dir>")
    ap.add_argument("--calib", type=int, default=600)
    ap.add_argument("--threshold-rule", default="new_iou", choices=THRESHOLD_RULES)
    ap.add_argument("--calib-only", action="store_true", help="eval: only <eval-dir>/threshold.json")
    ap.add_argument("--eval-dir", default="eval", help="eval / report folder under --run")
    ap.add_argument("--every", type=int, default=1, help="eval: every k-th held-out sample (smoke runs)")
    ap.add_argument("--limit", type=int, default=0, help="eval: at most this many per held-out recording")
    ap.add_argument("--out", default="onnx", help="export: folder under --run")
    ap.add_argument("--parity-every", type=int, default=20, help="export: every k-th held-out sample for the parity check")
    ap.add_argument("--tol-traj", type=float, default=None, help="export: m, largest trajectory difference on valid slots")
    ap.add_argument("--tol-prob", type=float, default=None, help="export: largest mode probability difference on valid slots")
    ap.add_argument("--latency-calls", type=int, default=300)
    args = ap.parse_args(argv)
    if args.stage == "tensorize":
        names = [n for n in args.names.split(",") if n] or sorted(p.name for p in pathlib.Path(args.root).iterdir()
                                                                   if (p / "samples.jsonl").exists())
        tensorize(args.root, pathlib.Path(args.tensors), names, args.jobs, args.force)
        return 0
    if not args.run:
        ap.error("--run is required")
    if args.stage == "train":
        return train(args)
    if args.stage == "export":
        from bev import agents_onnx
        _, code = agents_onnx.export_run(args.run, args.checkpoint, args.out, args.parity_every,
                                         agents_onnx.TOL_TRAJ_M if args.tol_traj is None else args.tol_traj,
                                         agents_onnx.TOL_PROB if args.tol_prob is None else args.tol_prob,
                                         calls=args.latency_calls)
        return code
    if args.baselines is None:
        args.baselines = pathlib.Path(args.run) / args.eval_dir
    if args.stage == "baselines":
        baselines(pathlib.Path(args.run), args.root, args.baselines, args.jobs)
    elif args.stage == "eval":
        eval_stage(args)
    else:
        report(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
