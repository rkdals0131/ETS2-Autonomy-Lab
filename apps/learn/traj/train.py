"""Stage B (docs/40): imitation of the rule stack's trajectory, evaluation, ONNX export, latency
and the report. From apps/learn (the GPU environment by default):

    .venv-cuda/Scripts/python -m traj inspect --src ../sim/out/batch-s36             # read only, C7 check
    .venv-cuda/Scripts/python -m traj cache   --src ../sim/out --out runs/traj/cache-v1
    .venv-cuda/Scripts/python -m traj all     --cache runs/traj/cache-v1 --run runs/traj/check --plan check
    (or one step at a time: train --name ..., eval, export, report)

run layout: <run>/run.json (the cache and the split rule), split.json (episode indices of train,
val and test: whole groups, scene.split_groups), entries/<name>/ (model.pt, train.json, train.log,
eval.json, pred_test.npz, model.onnx, latency.json), baselines/<name>/ (eval.json,
pred_test.npz), report/ (results.md, results.json, PNG figures). Every step skips what is done.

Training (fit): the loss of nets.training_loss, AdamW, a linear warmup then cosine decay to 5 % of
the rate, gradient norm clipped to 1, a fixed seed (the network and the batch order: randperm on
the CPU generator, so the GPU and the CPU see the same batches), validation after every epoch, the
epoch with the lowest validation loss kept, early stop after `patience` epochs without a better
one, and a wall-time limit (`minutes`). Device: devices.py (--device auto: the GPU when CUDA works;
a CUDA error part way trains again on the CPU). The split's arrays are copied to the GPU once
when they fit under --gpu-data-mib, else batches are copied each step. No data-loader workers.
--w-near and --near-s weight the loss of the output points up to near_s (point_weights; the single
and multi heads, the validation loss too). A network reads the object columns of the grid it was
trained on (arch "obj_pt", grid "obj_route"); evaluated on a cache with the route-relative columns,
a network without them reads the first columns only (fit_obj_pts).
--profile adds each epoch's seconds per phase (history[].profile: batch assembly, forward and loss,
backward, optimizer, validation; the GPU synchronized at each phase's end, so profiled epochs are slower).
The flow head trains on nets.flow_loss; its validation loss is flow_loss too, with the noise and
the times drawn from a fixed seed per batch (the training generators untouched); its anchors are the k-means of the training
split's futures, computed before the first step and saved with the weights (train.json "anchors").
The flow2 head trains on nets.flow2_loss with the same anchors; its validation loss is
nets.flow2_eval_loss on the sampled candidates (no noise, so no seed).
Evaluation adds the candidate scorer (scorer.py): its pick per test sample (pred_test.npz "pick"),
the metrics of the picks ("scored", heads with K > 1), and per trajectory kind (top mode, pick,
target) the shares touching a predicted object, short of headway, breaking a light (red at the
crossing time) and overshooting another stop in force ("scorer", scorer.evaluate). Evaluation,
ONNX export (CPU) and latency (onnxruntime CPU, one thread, one scene per call, 50 warm-up calls then `calls` timed: median and p99) follow.
"""
import argparse
import copy
import dataclasses
import json
import math
import os
import pathlib
import sys
import time
import warnings

import numpy as np
import torch

import devices as D

from . import metrics as MX
from . import nets as N
from . import scene as S
from . import scorer as SC

TRAIN_DEFAULTS = {"epochs": 60, "minutes": 4.0, "batch": 256, "lr": 5e-4, "weight_decay": 1e-4, "warmup": 0.03,
                  "patience": 8, "seed": 1, "w_yaw": 5.0, "w_v": 1.0, "w_cls": 1.0, "w_handover": 1.0, "handover_s": 1.0,
                  "w_near": 1.0, "near_s": 1.0}
PLANS = {
    # The check of this bundle (S37): small networks on the v1 samples, a few minutes each (30 epochs
    # of about 5.5 s on the GPU for 21.5k samples: the whole cosine schedule fits under the limit).
    "check": {"entries": [{"name": "single-100k", "size": "100k", "head": "single"},
                          {"name": "multi-100k", "size": "100k", "head": "multi", "modes": 6}],
              "train": {"epochs": 30, "minutes": 5.0}},
    # The study after the teacher settles (docs/40 B/C): three sizes x two heads, at most 30 min each
    # (fit() shortens the schedule of an entry whose 100 epochs would not fit).
    "full": {"entries": [{"name": f"{h}-{s}", "size": s, "head": h, **({"modes": 6} if h == "multi" else {})}
                         for s in N.SIZES for h in ("single", "multi")],
             "train": {"minutes": 30.0, "epochs": 100, "patience": 10}},
    # The unit test's: one step.
    "tiny": {"entries": [{"name": "single-100k", "size": "100k", "head": "single"},
                         {"name": "multi-100k", "size": "100k", "head": "multi", "modes": 3},
                         {"name": "flow-100k", "size": "100k", "head": "flow", "modes": 3, "flow_steps": 2},
                         {"name": "flow2-100k", "size": "100k", "head": "flow2", "modes": 3, "flow_steps": 2}],
             "train": {"epochs": 1, "minutes": 1.0, "max_steps": 1, "batch": 4}},
}


def write_json(path, data):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", newline="\n", encoding="utf-8") as f:
        json.dump(data, f, indent=1, default=_default)
    os.replace(tmp, path)


def _default(x):
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.floating,)):
        return float(x)
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (set, tuple)):
        return list(x)
    return str(x)


def read_json(path, default=None):
    path = pathlib.Path(path)
    return json.loads(path.read_text(encoding="utf-8")) if path.exists() else default


def lower_priority():
    import ctypes
    import os
    try:
        if os.name == "nt":
            api = ctypes.windll.kernel32
            api.SetPriorityClass(api.GetCurrentProcess(), 0x4000)  # BELOW_NORMAL_PRIORITY_CLASS
        else:
            os.nice(5)
    except OSError:
        pass


# ---- Run, split and data ------------------------------------------------------------------------
def open_run(run, cache=None, test_share=0.2, val_share=0.1, split_seed=1, log=print):
    """(arrays, cache info, split) of a run; the first call records the cache and makes the split."""
    run = pathlib.Path(run)
    info_path = run / "run.json"
    meta = read_json(info_path)
    if meta is None:
        if cache is None:
            raise SystemExit(f"{run}: no run.json; give --cache")
        meta = {"cache": str(pathlib.Path(cache).resolve()), "test_share": test_share, "val_share": val_share,
                "split_seed": split_seed}
        write_json(info_path, meta)
    elif cache is not None and pathlib.Path(cache).resolve() != pathlib.Path(meta["cache"]):
        raise SystemExit(f"{run} uses the cache {meta['cache']}, not {cache}")
    arrays, info = S.load_cache(meta["cache"])
    split = read_json(run / "split.json")
    if split is None:
        split = S.split_groups(info, meta["test_share"], meta["val_share"], meta["split_seed"])
        for part in ("train", "val", "test"):
            split[f"{part}_samples"] = int(len(S.indices(arrays, split[part])))
        split["groups"] = {part: sorted({info["episode_list"][e]["group"] for e in split[part]}) for part in ("train", "val", "test")}
        write_json(run / "split.json", split)
        log(f"split by {split['unit']} (seed {split['seed']}): train {split['train_samples']} samples / {len(split['train'])} episodes, "
            f"val {split['val_samples']} / {len(split['val'])}, test {split['test_samples']} / {len(split['test'])}")
    return arrays, info, split


class Split:
    """The arrays of some samples: model inputs and targets as torch tensors (on the device when
    on_device), the auxiliary arrays as numpy for the metrics."""

    def __init__(self, arrays, idx, device, on_device=False, weight=None, obj_pt=None):
        idx = np.asarray(idx)
        self.n, self.device, self.on_device = len(idx), torch.device(device), on_device
        self.data = {k: torch.from_numpy(np.ascontiguousarray(arrays[k][idx], dtype=np.float32))
                     for k in S.INPUT_NAMES + S.TARGET_NAMES}
        self.data["obj_pts"] = fit_obj_pts(self.data["obj_pts"], obj_pt)
        self.data["weight"] = torch.from_numpy(np.ones(len(idx), np.float32) if weight is None else np.asarray(weight, np.float32))
        if on_device:
            self.data = {k: v.to(self.device) for k, v in self.data.items()}
        self.aux = {k: np.asarray(arrays[k][idx]) for k in S.AUX_NAMES + S.TARGET_NAMES}

    def nbytes(self):
        return sum(v.numel() * v.element_size() for v in self.data.values())

    def batch(self, sel):
        if self.on_device:
            sel = sel.to(self.device)
        get = lambda k: self.data[k][sel].to(self.device, non_blocking=True)
        return [get(k) for k in S.INPUT_NAMES], get("target"), get("target_mask")

    def weight(self, sel):
        if self.on_device:
            sel = sel.to(self.device)
        return self.data["weight"][sel].to(self.device, non_blocking=True)


def fit_obj_pts(obj_pts, obj_pt):
    """obj_pts [..., C] for a network that reads obj_pt columns: the first obj_pt (a cache with the
    route-relative columns read by a network without them; the columns before are the same); as is
    when obj_pt is None or C."""
    if obj_pt is None or obj_pts.shape[-1] == obj_pt:
        return obj_pts
    if obj_pts.shape[-1] < obj_pt:
        raise ValueError(f"the network reads {obj_pt} object columns, the cache has {obj_pts.shape[-1]}")
    return obj_pts[..., :obj_pt].contiguous()


def make_split(arrays, idx, device, gpu_data_mib, weight=None, obj_pt=None):
    """A Split on the device when the arrays fit under gpu_data_mib (GPU only); obj_pt as fit_obj_pts."""
    device = torch.device(device)
    per = sum(int(np.prod(arrays[k].shape[1:])) * 4 for k in S.INPUT_NAMES + S.TARGET_NAMES)
    on = device.type == "cuda" and per * len(idx) <= gpu_data_mib * 2**20
    return Split(arrays, idx, device, on_device=on, weight=weight, obj_pt=obj_pt)


def sample_weights(arrays, idx, cfg):
    """Per-sample training weights: w_handover for the samples taken within handover_s after the
    stack took over from a policy (stack_s), 1 for the rest; None when w_handover is 1."""
    if cfg.get("w_handover", 1.0) == 1.0:
        return None
    s = np.asarray(arrays["stack_s"][np.asarray(idx)], dtype=np.float64)
    return np.where((s >= 0) & (s <= cfg["handover_s"] + 1e-6), cfg["w_handover"], 1.0)


def point_weights(times, cfg):
    """Per output point weights of the loss [T]: w_near for the points at or before near_s, 1 for the
    rest; None when w_near is 1."""
    if cfg.get("w_near", 1.0) == 1.0:
        return None
    t = np.asarray(times, dtype=np.float64)
    return np.where(t <= cfg["near_s"] + 1e-6, cfg["w_near"], 1.0).astype(np.float32)


# ---- Training -----------------------------------------------------------------------------------
def evaluate_loss(net, split, cfg, batch=512, point_weight=None):
    """Mean loss (point_weight as loss_terms'), ADE, ADE over the executed span (metrics.EXEC_S) and
    FDE at the last time over a split (the most likely mode)."""
    net.eval()
    total, count, ade, fde, nf = 0.0, 0, 0.0, 0, 0
    loss_sum = torch.zeros((), dtype=torch.float64, device=split.device)
    with torch.no_grad():
        trajs, logits = [], []
        for i in range(0, split.n, batch):
            sel = torch.arange(i, min(split.n, i + batch))
            inputs, target, tmask = split.batch(sel)
            traj, lg = net(*inputs)
            if net.arch["head"] == "flow2":
                loss = N.flow2_eval_loss(net, traj, lg, target, tmask, cfg)
            elif net.arch["head"] == "flow":
                cuda = torch.device(split.device).type == "cuda"
                with torch.random.fork_rng(devices=[torch.device(split.device)] if cuda else []):
                    torch.manual_seed(i)
                    loss, _ = N.flow_loss(net, inputs, target, tmask, cfg["w_cls"])
            else:
                loss, _ = N.loss_terms(traj, lg, target, tmask, cfg["w_yaw"], cfg["w_v"], cfg["w_cls"], point_weight=point_weight)
            loss_sum += loss.double() * len(sel)
            trajs.append(traj.cpu())
            logits.append(lg.cpu())
    if not trajs:
        return {"loss": float("nan"), "ade": float("nan"), "ade_exec": float("nan"), "fde": float("nan")}
    pred = MX.best_mode(torch.cat(trajs).numpy(), torch.cat(logits).numpy())
    target, mask = split.aux["target"], split.aux["target_mask"]
    s = MX.summary(pred, target, mask, np.arange(1, target.shape[1] + 1, dtype=np.float64))
    last = mask[:, -1] > 0.5
    disp = np.linalg.norm(pred[..., :2] - target[..., :2], axis=-1)
    return {"loss": float(loss_sum) / max(1, split.n), "ade": s["ade"], "ade_exec": s["ade_exec"],
            "fde": float(disp[last, -1].mean()) if last.any() else float("nan")}


class PhaseClock:
    """Seconds per named phase between laps; on CUDA each lap waits for the device first, so a phase
    holds the GPU work it queued (the profile slows training down)."""

    def __init__(self, device):
        self.cuda = torch.device(device).type == "cuda"
        self.device = device
        self.sums, self.t = {}, None

    def _now(self):
        if self.cuda:
            torch.cuda.synchronize(self.device)
        return time.perf_counter()

    def start(self):
        self.sums, self.t = {}, self._now()

    def lap(self, name):
        now = self._now()
        self.sums[name] = self.sums.get(name, 0.0) + now - self.t
        self.t = now

    def totals(self):
        return {k: round(v, 4) for k, v in self.sums.items()}


def fit(net, train, val, cfg, log=print, point_weight=None):
    """Train net on the Split train (on train.device); returns a summary dict (module docstring).
    point_weight [T] (numpy) or None: loss_terms'."""
    device = train.device
    pw = None if point_weight is None else torch.as_tensor(point_weight, dtype=torch.float32, device=device)
    net.to(device)
    if device.type == "cuda":
        torch.cuda.reset_peak_memory_stats(device)
    opt = torch.optim.AdamW(net.parameters(), lr=cfg["lr"], weight_decay=cfg["weight_decay"])
    steps_per_epoch = max(1, math.ceil(train.n / cfg["batch"]))
    total_steps = max(1, cfg["epochs"] * steps_per_epoch)
    if cfg.get("max_steps"):
        total_steps = min(total_steps, int(cfg["max_steps"]))
    # The schedule: linear warm-up, then cosine down to 5 %. It is set by the epoch count; when the
    # time limit would cut it, it is shortened after the second epoch so that it still ends (below).
    plan = {"epochs": cfg["epochs"], "total": total_steps, "warm": int(cfg["warmup"] * total_steps)}

    def factor(step):
        warm, total_steps = plan["warm"], plan["total"]
        if step < warm:
            return (step + 1) / warm
        return 0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * min(1.0, (step - warm) / max(1, total_steps - warm))))

    sched = torch.optim.lr_scheduler.LambdaLR(opt, factor)
    limit = cfg["minutes"] * 60.0
    clock = PhaseClock(device) if cfg.get("profile") else None
    start = time.perf_counter()
    best, best_loss, best_epoch, history, steps, stop_reason = None, float("inf"), 0, [], 0, "epochs"
    for epoch in range(cfg["epochs"]):
        net.train()
        perm = torch.randperm(train.n)
        total = torch.zeros((), dtype=torch.float64, device=device)
        seen = 0
        if clock:
            clock.start()
        for i in range(0, train.n, cfg["batch"]):
            sel = perm[i:i + cfg["batch"]]
            inputs, target, tmask = train.batch(sel)
            weight = train.weight(sel)
            if clock:
                clock.lap("batch")
            loss, _ = N.training_loss(net, inputs, target, tmask, cfg, weight=weight, point_weight=pw)
            if clock:
                clock.lap("forward")
            opt.zero_grad(set_to_none=True)
            loss.backward()
            if clock:
                clock.lap("backward")
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            sched.step()
            total += loss.detach().double() * len(sel)
            if clock:
                clock.lap("optimizer")
            seen += len(sel)
            steps += 1
            if cfg.get("max_steps") and steps >= cfg["max_steps"]:
                stop_reason = "max_steps"
                break
            if time.perf_counter() - start > limit:
                stop_reason = "minutes"
                break
        row = {"epoch": epoch + 1, "steps": steps, "loss": float(total) / max(1, seen), "lr": sched.get_last_lr()[0],
               "wall_s": time.perf_counter() - start}
        if clock:
            clock.lap("epoch_end")
        if val is not None and val.n:
            v = evaluate_loss(net, val, cfg, point_weight=pw)
            row.update(val_loss=v["loss"], val_ade=v["ade"], val_ade_exec=v["ade_exec"], val_fde=v["fde"])
            if v["loss"] < best_loss:
                best_loss, best_epoch = v["loss"], epoch + 1
                best = {k: t.detach().clone() for k, t in net.state_dict().items()}
        if clock:
            clock.lap("validation")
            row["profile"] = clock.totals()
        history.append(row)
        log(f"epoch {epoch + 1} loss {row['loss']:.4f} lr {row['lr']:.2e}"
            + (f" val_loss {row['val_loss']:.4f} val_ade {row['val_ade']:.3f} m val_ade_exec {row['val_ade_exec']:.3f} m "
               f"val_fde {row['val_fde']:.3f} m" if "val_loss" in row else "")
            + f" {row['wall_s']:.0f} s"
            + (f" profile {json.dumps(row['profile'])}" if "profile" in row else ""))
        if stop_reason != "epochs":
            break
        if epoch == 1 and not cfg.get("max_steps") and plan["epochs"] > 2:
            per = history[1]["wall_s"] - history[0]["wall_s"]
            fit = 2 + int(max(0.0, 0.97 * limit - history[1]["wall_s"]) // max(per, 1e-9))
            if fit < plan["epochs"]:
                plan.update(epochs=max(3, fit), total=max(3, fit) * steps_per_epoch,
                            warm=min(plan["warm"], int(cfg["warmup"] * max(3, fit) * steps_per_epoch)))
                log(f"epochs {cfg['epochs']} -> {plan['epochs']}: {per:.1f} s per epoch, so the schedule ends within "
                    f"{cfg['minutes']:g} min")
        if epoch + 1 >= plan["epochs"]:
            break
        if val is not None and cfg["patience"] and epoch + 1 - best_epoch >= cfg["patience"]:
            stop_reason = "patience"
            break
    if best is not None:
        net.load_state_dict(best)
    net.eval()
    wall = time.perf_counter() - start
    out = {"epochs_run": len(history), "epochs_planned": plan["epochs"], "best_epoch": best_epoch or len(history),
           "steps": steps, "stop": stop_reason,
           "wall_s": wall, "device": device.type, "samples_per_s": steps * cfg["batch"] / max(wall, 1e-9), "history": history,
           "data_on_device": train.on_device}
    if device.type == "cuda":
        out["cuda_peak_mib"] = torch.cuda.max_memory_allocated(device) / 2**20
    return out


def train_cfg(plan, overrides=None):
    cfg = dict(TRAIN_DEFAULTS)
    cfg.update(plan.get("train", {}))
    cfg.update({k: v for k, v in (overrides or {}).items() if v is not None})
    return cfg


def train_entry(run, entry, cfg, device="auto", gpu_data_mib=1536, cache=None, log=print):
    """Train one entry ({"name", "size", "head", "modes"?}); writes entries/<name>/. Skipped when
    train.json exists."""
    run = pathlib.Path(run)
    out = run / "entries" / entry["name"]
    if (out / "train.json").exists():
        log(f"{entry['name']}: trained (skipped)")
        return read_json(out / "train.json")
    out.mkdir(parents=True, exist_ok=True)
    arrays, info, split = open_run(run, cache, log=log)
    grid = S.grid_of(info)
    log_f = open(out / "train.log", "w", newline="\n", encoding="utf-8")

    def tee(text):
        log_f.write(text + "\n")
        log_f.flush()
        log(f"[{entry['name']}] {text}")

    dev = D.pick(device, tee)
    torch.manual_seed(cfg["seed"])
    flow = {k: entry[k] for k in ("flow_steps", "flow_noise", "field", "field_blocks") if k in entry}
    net = N.build(entry.get("size"), entry.get("head", "single"), entry.get("modes", 6), grid.steps, obj_pt=grid.obj_pt, **flow)
    pw = point_weights(grid.times, cfg)
    if pw is not None and net.arch["head"] in N.FLOW_HEADS:
        raise SystemExit(f"{entry['name']}: w_near is for the single and multi heads")
    tr = S.indices(arrays, split["train"])
    va = S.indices(arrays, split["val"])
    anchors = None
    if net.arch["head"] in N.FLOW_HEADS:
        t0 = time.perf_counter()
        anchors = N.kmeans_anchors(arrays["target"][tr], arrays["target_mask"][tr], net.k, seed=cfg["seed"])
        net.set_anchors(anchors)
        tee(f"{net.k} anchors by k-means of the training futures in {time.perf_counter() - t0:.1f} s; at the last point "
            f"(x m, y m, v m/s): " + ", ".join(f"({a[-1, 0]:.1f}, {a[-1, 1]:.1f}, {a[-1, 3]:.1f})" for a in anchors))
    initial = {k: v.clone() for k, v in net.state_dict().items()}
    rng = torch.get_rng_state()
    wtr = sample_weights(arrays, tr, cfg)
    tee(f"{N.parameter_count(net)} parameters ({entry.get('size')}, head {net.arch['head']}, K {net.k}, {grid.steps} points "
        f"every {grid.step} s), {len(tr)} train + {len(va)} val samples, device {D.describe(dev)}, cfg {cfg}"
        + (f", {int(np.sum(wtr != 1.0))} samples weighted {cfg['w_handover']:g}" if wtr is not None else "")
        + (f", point weights {pw.tolist()}" if pw is not None else "")
        + f", object columns {grid.obj_pt}")
    try:
        t0 = time.perf_counter()
        train, val = make_split(arrays, tr, dev, gpu_data_mib, wtr), make_split(arrays, va, dev, gpu_data_mib)
        if cfg.get("profile"):
            tee(f"profile: splits ready in {time.perf_counter() - t0:.1f} s, train {train.nbytes() / 2**20:.0f} MiB "
                f"(on the device: {train.on_device}), val {val.nbytes() / 2**20:.0f} MiB (on the device: {val.on_device})")
        result = fit(net, train, val, cfg, tee, point_weight=pw)
    except Exception as exc:
        if not (device == "auto" and dev.type == "cuda" and D.is_cuda_error(exc)):
            raise
        tee(f"CUDA error ({D.short(exc)}); training again from the start on the CPU")
        net.to("cpu")
        net.load_state_dict(initial)
        D.release()
        torch.set_rng_state(rng)
        dev = torch.device("cpu")
        result = fit(net, make_split(arrays, tr, dev, 0, wtr), make_split(arrays, va, dev, 0), cfg, tee, point_weight=pw)
        result["fallback"] = D.short(exc)
    tee(f"trained on {result['device']} in {result['wall_s']:.0f} s, {result['epochs_run']} epochs (best {result['best_epoch']}, "
        f"stop: {result['stop']})")
    log_f.close()
    state = {k: v.detach().cpu() for k, v in net.state_dict().items()}
    torch.save({"model": state, "arch": net.arch, "grid": dataclasses.asdict(grid), "cache": str(info.get("roots")),
                "entry": entry, "cfg": cfg, "format": "ets2-traj-checkpoint", "version": 1}, out / "model.pt")
    summary = {**entry, "params": N.parameter_count(net), "arch": net.arch, "cfg": cfg, "device_name": D.name(result["device"]),
               "torch": torch.__version__, "train_samples": int(len(tr)), "val_samples": int(len(va)), **result}
    if anchors is not None:
        summary["anchors"] = anchors.tolist()
    write_json(out / "train.json", summary)
    return summary


def load_model(path):
    data = torch.load(path, map_location="cpu", weights_only=False)
    if data.get("format") != "ets2-traj-checkpoint":
        raise ValueError(f"{path}: not a trajectory checkpoint")
    net = N.from_arch(data["arch"])
    grid = S.Grid(**data["grid"])
    if net.arch["obj_pt"] != grid.obj_pt:
        raise ValueError(f"{path}: the network reads {net.arch['obj_pt']} object columns, its grid makes {grid.obj_pt}")
    net.load_state_dict(data["model"])
    net.eval()
    return net, data


# ---- Evaluation ---------------------------------------------------------------------------------
def predict(net, split, batch=512):
    net.eval()
    trajs, logits = [], []
    with torch.no_grad():
        for i in range(0, split.n, batch):
            inputs, _, _ = split.batch(torch.arange(i, min(split.n, i + batch)))
            t, l = net(*inputs)
            trajs.append(t.cpu())
            logits.append(l.cpu())
    if not trajs:
        return np.zeros((0, net.k, net.steps, 4), np.float32), np.zeros((0, net.k), np.float32)
    return torch.cat(trajs).numpy(), torch.cat(logits).numpy()


def eval_entry(run, name, device="auto", log=print):
    run = pathlib.Path(run)
    out = run / "entries" / name
    if (out / "eval.json").exists():
        log(f"{name}: evaluated (skipped)")
        return read_json(out / "eval.json")
    arrays, info, split = open_run(run, log=log)
    grid = S.grid_of(info)
    net, _ = load_model(out / "model.pt")
    dev = D.pick(device, log)
    obj_pt = net.arch["obj_pt"]
    test = make_split(arrays, S.indices(arrays, split["test"]), dev, 1536, obj_pt=obj_pt)
    start = time.perf_counter()
    try:
        traj, logits = predict(net.to(dev), test)
    except Exception as exc:
        if not (device == "auto" and dev.type == "cuda" and D.is_cuda_error(exc)):
            raise
        log(f"{name}: CUDA failed ({D.short(exc)}); predicting on the CPU")
        D.release()
        dev = torch.device("cpu")
        test = make_split(arrays, S.indices(arrays, split["test"]), dev, 0, obj_pt=obj_pt)
        traj, logits = predict(net.to(dev), test)
    wall = time.perf_counter() - start
    result = MX.evaluate(traj, logits, test.aux, grid.times)
    result.update(name=name, kind="model", predict_s=wall, predict_device=dev.type, test_samples=test.n)
    t0 = time.perf_counter()
    idx = S.indices(arrays, split["test"])
    data = {k: np.asarray(arrays[k][idx]) for k in SC.KEYS + ("target", "target_mask", "situation")}
    sc = SC.evaluate(traj, logits, data, grid.times)
    result["scorer"] = {**sc["summary"], "score_s": time.perf_counter() - t0}
    if traj.shape[1] > 1:
        chosen = traj[np.arange(len(traj)), sc["pick"]][:, None]
        scored = MX.evaluate(chosen, np.zeros((len(traj), 1), np.float32), test.aux, grid.times)
        result["scored"] = {k: scored[k] for k in ("all", "situations", "stop")}
    np.savez_compressed(out / "pred_test.npz", traj=traj.astype(np.float32), logits=logits.astype(np.float32), pick=sc["pick"])
    write_json(out / "eval.json", result)
    a = result["all"]
    log(f"{name}: ADE {a['ade']:.3f} m, FDE@8 {a['fde_8']:.3f} m, lat {a['lat']:.3f} m, lon {a['lon']:.3f} m on {a['n']} test samples; "
        f"up to {MX.EXEC_S:g} s: ADE {a['ade_exec']:.3f} m, lon {a['lon_exec']:.3f} m, lat {a['lat_exec']:.3f} m, v {a['v_mae_exec']:.3f} m/s")
    s = result["scorer"]
    for kind in ("top", "scored", "target"):
        log(f"{name} {kind}: collide {s[kind]['collide']['share']:.3f}, following {s[kind]['collide_following']['share']:.3f} "
            f"(n {s[kind]['collide_following']['n']}), headway short {s[kind]['headway_short']['share']:.3f}, "
            f"light cross {s[kind]['light_cross']['share']:.3f} (n {s[kind]['light_cross']['n']}), "
            f"any light {s[kind]['light_cross_any']['share']:.3f} (n {s[kind]['light_cross_any']['n']}), "
            f"other stops {s[kind]['stop_cross']['share']:.3f} (n {s[kind]['stop_cross']['n']})")
    if "scored" in result:
        b = result["scored"]["all"]
        log(f"{name} scored: ADE {b['ade']:.3f} m, FDE@8 {b['fde_8']:.3f} m, pick differs from the top mode in {s['changed']:.3f}; "
            f"min-of-K ADE {result['min_of_k']['min_ade']:.3f} m")
    return result


def eval_baselines(run, log=print):
    run = pathlib.Path(run)
    arrays, info, split = open_run(run, log=log)
    grid = S.grid_of(info)
    test = Split(arrays, S.indices(arrays, split["test"]), "cpu")
    out = {}
    for name, fn in N.BASELINES.items():
        path = run / "baselines" / name
        if (path / "eval.json").exists():
            out[name] = read_json(path / "eval.json")
            continue
        start = time.perf_counter()
        traj = fn(test.aux, grid)[:, None].astype(np.float32)
        logits = np.zeros((len(traj), 1), np.float32)
        result = MX.evaluate(traj, logits, test.aux, grid.times)
        result.update(name=name, kind="baseline", predict_s=time.perf_counter() - start, test_samples=test.n)
        path.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path / "pred_test.npz", traj=traj, logits=logits)
        write_json(path / "eval.json", result)
        a = result["all"]
        log(f"baseline {name}: ADE {a['ade']:.3f} m, FDE@8 {a['fde_8']:.3f} m, lat {a['lat']:.3f} m, lon {a['lon']:.3f} m")
        out[name] = result
    return out


# ---- ONNX ---------------------------------------------------------------------------------------
def onnx_metadata(net, grid):
    return {"contract": "ets2-traj-draft",
            "note": "ONNX inputs and outputs are not a contract yet (docs/42 C7); decided when the model joins the planner",
            "inputs": ",".join(S.INPUT_NAMES), "outputs": ",".join(S.OUTPUT_NAMES),
            "frame": "ego base_link, x forward, y left (C7)", "columns": "x_m,y_m,yaw_rad,v_mps",
            "step_s": f"{grid.step:g}", "horizon_s": f"{grid.horizon:g}", "steps": str(net.steps), "modes": str(net.k),
            "head": net.arch["head"], "grid": json.dumps(dataclasses.asdict(grid))}


def export(net, path, example, grid):
    """ONNX (opset 17, TorchScript exporter as stage A) with a dynamic batch axis and metadata."""
    import onnx
    net = copy.deepcopy(net).cpu().eval()
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    axes = {k: {0: "N"} for k in S.INPUT_NAMES + S.OUTPUT_NAMES}
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        torch.onnx.export(net, tuple(example), str(path), input_names=list(S.INPUT_NAMES), output_names=list(S.OUTPUT_NAMES),
                          dynamic_axes=axes, opset_version=17, dynamo=False)
    model = onnx.load(str(path))
    del model.metadata_props[:]
    for k, v in onnx_metadata(net, grid).items():
        e = model.metadata_props.add()
        e.key, e.value = k, v
    onnx.save(model, str(path))
    return path


def feeds_of(split, sel):
    inputs, _, _ = split.batch(torch.as_tensor(sel))
    return {k: v.cpu().numpy() for k, v in zip(S.INPUT_NAMES, inputs)}


def parity(net, path, split, tolerance=1e-3, seed=0):
    """onnxruntime against torch (CPU) on batches of 1, 7 and 64 samples of the split: the largest
    absolute difference of the trajectories (m, rad, m/s) and the mode logits."""
    import onnxruntime as ort
    net = copy.deepcopy(net).cpu().eval()
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    names = [i.name for i in session.get_inputs()], [o.name for o in session.get_outputs()]
    ok = names == (list(S.INPUT_NAMES), list(S.OUTPUT_NAMES))
    rng = np.random.default_rng(seed)
    worst_t = worst_l = 0.0
    total = 0
    for n in (1, 7, 64):
        sel = np.sort(rng.choice(split.n, size=min(n, split.n), replace=False))
        feeds = feeds_of(split, sel)
        traj, logits = session.run(list(S.OUTPUT_NAMES), feeds)
        with torch.no_grad():
            tt, tl = net(*[torch.from_numpy(feeds[k]) for k in S.INPUT_NAMES])
        ok &= traj.shape == tuple(tt.shape) and logits.shape == tuple(tl.shape)
        worst_t = max(worst_t, float(np.abs(traj - tt.numpy()).max()))
        worst_l = max(worst_l, float(np.abs(logits - tl.numpy()).max()))
        total += len(sel)
    meta = dict(session.get_modelmeta().custom_metadata_map)
    ok = bool(ok and worst_t <= tolerance and worst_l <= tolerance and meta.get("contract") == "ets2-traj-draft")
    return {"ok": ok, "samples": total, "max_abs_traj": worst_t, "max_abs_logits": worst_l, "tolerance": tolerance, "metadata": meta}


def latency(path, split, calls=1000, threads=1, warmup=50):
    """onnxruntime CPU, `threads` intra-op threads, sequential, one scene per call (us)."""
    import onnxruntime as ort
    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    so.inter_op_num_threads = 1
    so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    session = ort.InferenceSession(str(path), so, providers=["CPUExecutionProvider"])
    pick = np.random.default_rng(0).choice(split.n, size=min(64, split.n), replace=False)
    feeds = [feeds_of(split, [i]) for i in pick]
    for k in range(warmup):
        session.run(None, feeds[k % len(feeds)])
    times = np.empty(calls)
    for k in range(calls):
        t = time.perf_counter_ns()
        session.run(None, feeds[k % len(feeds)])
        times[k] = (time.perf_counter_ns() - t) / 1000
    return {"calls": calls, "threads": threads, "median_us": float(np.median(times)), "p99_us": float(np.percentile(times, 99)),
            "mean_us": float(times.mean()), "min_us": float(times.min()), "max_us": float(times.max()),
            "within_100ms": bool(np.percentile(times, 99) < 100_000)}


def export_entry(run, name, calls=1000, log=print):
    run = pathlib.Path(run)
    out = run / "entries" / name
    if (out / "latency.json").exists():
        log(f"{name}: exported (skipped)")
        return read_json(out / "latency.json")
    arrays, info, split = open_run(run, log=log)
    grid = S.grid_of(info)
    net, _ = load_model(out / "model.pt")
    test = Split(arrays, S.indices(arrays, split["test"]), "cpu", obj_pt=net.arch["obj_pt"])
    example = [torch.from_numpy(v) for v in feeds_of(test, [0, min(1, test.n - 1)]).values()]
    path = export(net, out / "model.onnx", example, grid)
    par = parity(net, path, test)
    lat = latency(path, test, calls)
    result = {"parity": par, **lat, "onnx_kib": path.stat().st_size / 1024}
    write_json(out / "latency.json", result)
    log(f"{name}: ONNX {result['onnx_kib']:.0f} KiB, parity {'PASS' if par['ok'] else 'FAIL'} (traj {par['max_abs_traj']:.1e}), "
        f"latency median {lat['median_us']:.0f} us, p99 {lat['p99_us']:.0f} us (1 thread)")
    return result


# ---- CLI ----------------------------------------------------------------------------------------
def plan_of(name):
    if name in PLANS:
        return copy.deepcopy(PLANS[name])
    return json.loads(pathlib.Path(name).read_text(encoding="utf-8"))


def entries_done(run):
    root = pathlib.Path(run) / "entries"
    return sorted(p.name for p in root.iterdir() if (p / "model.pt").exists()) if root.exists() else []


def cmd_cache(args):
    grid = S.Grid(step=args.step, horizon=args.horizon, past_step=args.past_step, past=args.past, lane_chunks=args.lane_chunks,
                  objects=args.objects, obj_route=args.obj_route)
    S.build_cache(args.src, args.out, grid, limit_episodes=args.limit_episodes)


def cmd_split(args):
    """A run on a cache with the groups of another run's split: an episode whose group was in that
    split's test or val goes there (a later cache that adds episodes of the same groups keeps the
    held-out part held out); --test-under <folder> keeps in the test only the episodes under that folder (the
    other run's own data, without the episodes added since)."""
    run = pathlib.Path(args.run)
    if (run / "split.json").exists():
        raise SystemExit(f"{run}: has a split")
    like = read_json(args.like)
    arrays, info = S.load_cache(args.cache)
    where = {g: part for part in ("test", "val") for g in like["groups"][part]}
    split = {"train": [], "val": [], "test": [], "unit": "group", "seed": like.get("seed"), "like": str(pathlib.Path(args.like).resolve())}
    for e in info["episode_list"]:
        part = where.get(e["group"], "train")
        if part == "test" and args.test_under and not pathlib.Path(e["path"]).resolve().is_relative_to(pathlib.Path(args.test_under).resolve()):
            continue
        split[part].append(e["index"])
    for part in ("train", "val", "test"):
        split[f"{part}_samples"] = int(len(S.indices(arrays, split[part])))
    split["groups"] = {part: sorted({info["episode_list"][e]["group"] for e in split[part]}) for part in ("train", "val", "test")}
    write_json(run / "run.json", {"cache": str(pathlib.Path(args.cache).resolve()), "split_like": split["like"]})
    write_json(run / "split.json", split)
    print(f"split like {args.like}: train {split['train_samples']} samples / {len(split['train'])} episodes, "
          f"val {split['val_samples']} / {len(split['val'])}, test {split['test_samples']} / {len(split['test'])}")


def cmd_inspect(args):
    S.inspect(args.src, S.Grid(step=args.step, horizon=args.horizon))


def _overrides(args):
    return {"epochs": args.epochs, "minutes": args.minutes, "batch": args.batch, "lr": args.lr, "patience": args.patience,
            "seed": args.seed, "max_steps": args.max_steps, "w_handover": args.w_handover, "handover_s": args.handover_s,
            "w_near": args.w_near, "near_s": args.near_s,
            "profile": True if args.profile else None}


def cmd_train(args):
    plan = plan_of(args.plan)
    cfg = train_cfg(plan, _overrides(args))
    if args.name:
        entry = {"name": args.name, "size": args.size, "head": args.head, **({"modes": args.modes} if args.head != "single" else {}),
                 **({"flow_steps": args.flow_steps, "flow_noise": N.FLOW_NOISE[args.head] if args.flow_noise is None else args.flow_noise}
                    if args.head in N.FLOW_HEADS else {}),
                 **({"field": args.field} if args.head == "flow2" and args.field else {})}
        entries = [entry]
    else:
        entries = plan["entries"]
    open_run(args.run, args.cache)
    for e in entries:
        train_entry(args.run, e, cfg, args.device, args.gpu_data_mib, args.cache)


def cmd_eval(args):
    eval_baselines(args.run)
    for name in entries_done(args.run):
        eval_entry(args.run, name, args.device)


def cmd_export(args):
    for name in entries_done(args.run):
        export_entry(args.run, name, args.calls)


def cmd_report(args):
    from . import report
    report.write(args.run)


def cmd_bench(args):
    """Training throughput (samples/s: forward, loss, backward, AdamW) per size and head on the
    cache's first samples, on the chosen device; for the time estimate of a plan."""
    arrays, info = S.load_cache(args.cache)
    grid = S.grid_of(info)
    dev = D.pick(args.device)
    n = min(args.samples, len(arrays["episode"]))
    data = make_split(arrays, np.arange(n), dev, 1536)
    cfg = dict(TRAIN_DEFAULTS)
    print(f"device {D.describe(dev)}, {n} samples on the device: {data.on_device}, batch {args.batch}")
    print("| size | head | parameters | samples/s | s per epoch of 10k samples |")
    print("|---|---|---|---|---|")
    for size in args.sizes.split(","):
        for head in args.heads.split(","):
            torch.manual_seed(0)
            net = N.build(size, head, 6, grid.steps, obj_pt=grid.obj_pt).to(dev)
            opt = torch.optim.AdamW(net.parameters(), lr=1e-4)
            done, t0 = 0, None
            for step in range(args.warmup + args.steps):
                if step == args.warmup:
                    if dev.type == "cuda":
                        torch.cuda.synchronize()
                    t0 = time.perf_counter()
                sel = torch.randint(0, n, (args.batch,))
                inputs, target, tmask = data.batch(sel)
                loss, _ = N.training_loss(net, inputs, target, tmask, cfg)
                opt.zero_grad(set_to_none=True)
                loss.backward()
                opt.step()
                done += args.batch if step >= args.warmup else 0
            if dev.type == "cuda":
                torch.cuda.synchronize()
            rate = done / (time.perf_counter() - t0)
            print(f"| {size} | {head} | {N.parameter_count(net)} | {rate:.0f} | {10000 / rate:.1f} |", flush=True)


def cmd_all(args):
    start = time.perf_counter()
    cmd_train(args)
    cmd_eval(args)
    cmd_export(args)
    cmd_report(args)
    print(f"all: {time.perf_counter() - start:.0f} s")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m traj", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    ap.add_argument("--threads", type=int, default=2, help="torch CPU threads")
    sub = ap.add_subparsers(dest="command", required=True)

    def grid_args(p):
        p.add_argument("--step", type=float, default=0.5, help="output step, s (0.1 also works)")
        p.add_argument("--horizon", type=float, default=8.0, help="output horizon, s")

    c = sub.add_parser("cache", help="read samples.jsonl (v1, v2) into a cache")
    c.add_argument("--src", nargs="+", required=True, help="folders (searched for samples.jsonl) or files")
    c.add_argument("--out", required=True)
    grid_args(c)
    c.add_argument("--past-step", type=float, default=0.5)
    c.add_argument("--past", type=float, default=1.0)
    c.add_argument("--lane-chunks", type=int, default=48)
    c.add_argument("--objects", type=int, default=32)
    c.add_argument("--limit-episodes", type=int, default=None)
    c.add_argument("--obj-route", action=argparse.BooleanOptionalAction, default=True,
                   help="the route-relative object columns (scene.route_relative); --no-obj-route: the cache version 1 columns")
    sp = sub.add_parser("split", help="a run whose split takes another run's held-out groups")
    sp.add_argument("--run", required=True)
    sp.add_argument("--cache", required=True)
    sp.add_argument("--like", required=True, help="the other run's split.json")
    sp.add_argument("--test-under", default=None, help="test: only the episodes under this folder")
    i = sub.add_parser("inspect", help="read only: what the reader sees (a C7 conformance check)")
    i.add_argument("--src", nargs="+", required=True)
    grid_args(i)

    def train_args(p):
        p.add_argument("--run", required=True)
        p.add_argument("--cache", default=None, help="the cache (first call of a run)")
        p.add_argument("--plan", default="check", help=f"{', '.join(PLANS)} or a JSON file")
        p.add_argument("--name", default=None, help="one entry instead of the plan's")
        p.add_argument("--size", default="100k", choices=N.SIZES)
        p.add_argument("--head", default="single", choices=N.HEADS)
        p.add_argument("--modes", type=int, default=6, help="K of multi and flow (flow: the k-means anchors)")
        p.add_argument("--flow-steps", type=int, default=3, help="flow, flow2: steps at inference")
        p.add_argument("--flow-noise", type=float, default=None,
                       help=f"flow, flow2: noise around the anchor in training (OUT_SCALE units; default {N.FLOW_NOISE})")
        p.add_argument("--field", type=int, default=None,
                       help="flow2: the field's width (default: the total parameters of multi with 6 modes at --size)")
        for k in ("epochs", "batch", "patience", "seed", "max_steps"):
            p.add_argument(f"--{k.replace('_', '-')}", type=int, default=None)
        for k in ("minutes", "lr"):
            p.add_argument(f"--{k}", type=float, default=None)
        p.add_argument("--w-handover", type=float, default=None, help="weight of the samples taken within --handover-s after a hand-over to the stack")
        p.add_argument("--handover-s", type=float, default=None)
        p.add_argument("--w-near", type=float, default=None, help="loss weight of the output points at or before --near-s (single, multi)")
        p.add_argument("--near-s", type=float, default=None)
        p.add_argument("--gpu-data-mib", type=float, default=1536, help="copy the split to the GPU once when under this")
        p.add_argument("--profile", action="store_true",
                       help="per epoch: batch assembly, forward, backward, optimizer, validation (seconds, the GPU synchronized at each)")
        D.add_argument(p)
        p.add_argument("--calls", type=int, default=1000, help="latency calls")

    t = sub.add_parser("train", help="train the plan's entries (or one: --name)")
    train_args(t)
    e = sub.add_parser("eval", help="test-split metrics of the baselines and every trained entry")
    e.add_argument("--run", required=True)
    D.add_argument(e)
    x = sub.add_parser("export", help="ONNX, parity and latency of every trained entry")
    x.add_argument("--run", required=True)
    x.add_argument("--calls", type=int, default=1000)
    r = sub.add_parser("report", help="results.md and figures")
    r.add_argument("--run", required=True)
    a = sub.add_parser("all", help="train, eval, export, report")
    train_args(a)
    b = sub.add_parser("bench", help="training samples/s per size and head (for a plan's time estimate)")
    b.add_argument("--cache", required=True)
    b.add_argument("--sizes", default=",".join(N.SIZES))
    b.add_argument("--heads", default=",".join(N.HEADS))
    b.add_argument("--samples", type=int, default=4096)
    b.add_argument("--batch", type=int, default=256)
    b.add_argument("--warmup", type=int, default=5)
    b.add_argument("--steps", type=int, default=30)
    D.add_argument(b)
    args = ap.parse_args(argv)
    if args.priority != "normal":
        lower_priority()
    torch.set_num_threads(args.threads)
    {"cache": cmd_cache, "split": cmd_split, "inspect": cmd_inspect, "train": cmd_train, "eval": cmd_eval, "export": cmd_export,
     "report": cmd_report, "all": cmd_all, "bench": cmd_bench}[args.command](args)


if __name__ == "__main__":
    main()
