"""Stage A of docs/40: how well networks of three structures (model.py: mlp, slots, attn) and five
sizes imitate the behavior tree, per situation, in open and closed loop, and how fast they run.

    python sweep.py plan    --plan default --measure --rates-from runs/sweep_smoke   # entries, wall-time estimate
    python sweep.py collect --run runs/sweep --plan default
    python sweep.py train   --run runs/sweep
    python sweep.py eval    --run runs/sweep
    python sweep.py report  --run runs/sweep

collect: one demonstration set through bc.py's collect (action set lane, the tree drives;
labels: bc.py). The arrays are also written uncompressed to <run>/data/*.npy (memory-mapped by
the trainings) and a fixed held-out split by episode to <run>/split.json: a seeded share of the
episodes (heldout_share), never trained on. <run>/plan.json keeps the plan; train and eval read it.
train: behavior cloning (bc.fit) for every entry of the plan (structure, size, data). data is the
number of training decisions (30k, 100k, 300k) or all: whole episodes of the training pool in a
fixed seeded order, cut at that many decisions (a smaller set is a prefix of a larger one). Of
those, a share of the episodes (val_share) is the validation for early stopping (the epoch with
the lowest validation loss is kept). Epochs: ceil(max_samples / decisions) between min_epochs and
max_epochs. Labels: tree (the tree's wish alone, keep where it has none) or mixed (bc.py's).
Finished entries are skipped (resumable): each writes <run>/entries/<name>/train.json as soon as
it is done. --jobs trainings at a time, --threads torch threads each, longest first.
eval, per entry (each part skipped when its file exists):
  (a) open loop on the held-out split (open_loop.json): accuracy, balanced accuracy (mean recall
      over the label classes), recall and precision per action, and per situation (SITUATIONS,
      from the observation alone: thresholds below). Reference rows: IDM+MOBIL's stored wish at
      the same decisions, and always keep.
  (b) latency (latency.json): ONNX export (export_onnx.py), parity on random and held-out inputs,
      then onnxruntime on the CPU with one thread, one observation per call: median and p99 over
      latency_calls calls after 50 warm-up calls. Sequential, in this process.
  (c) closed loop (closed.json and the episode CSVs) through evaluate.py: the checkpoint drives
      (run_episode, argmax) over the scenarios x seeds x minutes, and in shadow mode
      (shadow_episode: the tree drives, the checkpoint decides, agreement with the tree's labels)
      on the same seeds; baselines tree, idm_mobil and keep once in <run>/baselines.
report: <run>/report/results.csv (every entry and the reference rows), results.md (a table) and
PNG plots (size against balanced accuracy, per-situation accuracy, closed-loop metrics and
latency; data size against balanced accuracy).

Situations (overlapping; a decision can be in several; the observation of contract C2, docs/38):
  no_lead               lead valid (24) is 0
  slow_lead             a lead within 100 m (25) slower than the set speed (1) by more than
                        10 km/h: the tree's SlowLead (planning/world.hpp, range_m, margin_mps).
                        Not the relative speed (26) alone: following a slow lead, it is near 0
  side_blocked          an existing side lane (5, 6) holds a vehicle box (slot centre and length)
                        overlapping 23 m behind to 15 m ahead of the reference point: the rig
                        (-12.9 to +5.2 m, apps/sim EgoGeometry) and 10 m each way
  changing              the state machine (9-14) in Signal, WaitGap or Execute
  lane_end              a lane end within 1000 m (21 < 1); the simulator has none yet (empty)
  keep_right_possible   a right lane (6), not blocked as above, and no vehicle in it whose rear
                        is 0-150 m ahead of the front bumper and slower than the set speed by
                        more than 10 km/h (the tree's KeepRight range_m and SlowLead margin)
Every process this script starts runs below normal priority unless --priority normal.
"""
import argparse
import concurrent.futures as cf
import csv
import json
import math
import multiprocessing as mp
import os
import pathlib
import sys
import time

import numpy as np

import contract as C
import devices as D
import model as M

HERE = pathlib.Path(__file__).resolve().parent

# ---- Situations -------------------------------------------------------------------------------
SITUATIONS = ("no_lead", "slow_lead", "side_blocked", "changing", "lane_end", "keep_right_possible")
SLOW_LEAD_RANGE_M = 100.0            # SlowLead.range_m (planning/world.hpp)
SLOW_MARGIN_MPS = 10 / 3.6           # SlowLead.margin_mps
EGO_FRONT_M, EGO_REAR_M = 5.2, 12.9  # the rig around its reference point (apps/sim EgoGeometry)
SIDE_MARGIN_M = 10.0
SIDE_AHEAD_M, SIDE_BEHIND_M = EGO_FRONT_M + SIDE_MARGIN_M, EGO_REAR_M + SIDE_MARGIN_M
KEEP_RIGHT_RANGE_M = 150.0           # KeepRight.range_m (planning/behavior.hpp)
LEFT, RIGHT = 1, 2                   # lanes in the vehicle slots: followed, left, right


def situations(obs):
    """{name: bool [n]} for obs [n, 118] (contract C2 scales)."""
    obs = np.asarray(obs, dtype=np.float32)
    n = len(obs)
    speed, set_speed = obs[:, 0] * 25, obs[:, 1] * 25
    lead = obs[:, 24] > 0.5
    lead_gap, lead_speed = obs[:, 25] * 100, speed + obs[:, 26] * 10
    slots = obs[:, C.OBS_VEHICLES_AT:].reshape(n, C.OBS_LANES, C.OBS_SLOTS_PER_LANE, C.OBS_SLOT)
    valid = slots[..., 0] > 0.5
    centre, length = slots[..., 1] * 100, slots[..., 3] * 20
    vspeed = speed[:, None, None] + slots[..., 2] * 10
    overlap = valid & (centre - length / 2 < SIDE_AHEAD_M) & (centre + length / 2 > -SIDE_BEHIND_M)
    left_lane, right_lane = obs[:, 5] > 0.5, obs[:, 6] > 0.5
    blocked_left = left_lane & overlap[:, LEFT].any(1)
    blocked_right = right_lane & overlap[:, RIGHT].any(1)
    rear_ahead = centre - length / 2 - EGO_FRONT_M
    slower_right = (valid[:, RIGHT] & (rear_ahead[:, RIGHT] >= 0) & (rear_ahead[:, RIGHT] <= KEEP_RIGHT_RANGE_M)
                    & (vspeed[:, RIGHT] < set_speed[:, None] - SLOW_MARGIN_MPS)).any(1)
    return {
        "no_lead": ~lead,
        "slow_lead": lead & (lead_gap < SLOW_LEAD_RANGE_M) & (lead_speed < set_speed - SLOW_MARGIN_MPS),
        "side_blocked": blocked_left | blocked_right,
        "changing": (obs[:, 10] > 0.5) | (obs[:, 11] > 0.5) | (obs[:, 12] > 0.5),
        "lane_end": obs[:, 21] < 1 - 1e-6,
        "keep_right_possible": right_lane & ~blocked_right & ~slower_right,
    }


def balanced_accuracy(pred, label):
    present = np.unique(label)
    return float(np.mean([(pred[label == a] == a).mean() for a in present])) if len(present) else float("nan")


def open_loop_metrics(pred, label, sit=None):
    """Accuracy, balanced accuracy, per lane action recall and precision; per situation n,
    accuracy and balanced accuracy (NaN when the situation has no decisions)."""
    pred, label = np.asarray(pred), np.asarray(label)
    out = {"n": int(len(label)), "accuracy": float((pred == label).mean()) if len(label) else float("nan"),
           "balanced_accuracy": balanced_accuracy(pred, label),
           "keep_share": float((label == C.KEEP).mean()) if len(label) else float("nan")}
    for a in C.LANE_ACTIONS:
        name = C.ACTIONS[a]
        tp, n_true, n_pred = int(((pred == a) & (label == a)).sum()), int((label == a).sum()), int((pred == a).sum())
        out[f"{name}_n"] = n_true
        out[f"{name}_recall"] = tp / n_true if n_true else float("nan")
        out[f"{name}_precision"] = tp / n_pred if n_pred else float("nan")
    for s, where in (sit or {}).items():
        k = int(where.sum())
        out[f"sit_{s}_n"] = k
        out[f"sit_{s}_acc"] = float((pred[where] == label[where]).mean()) if k else float("nan")
        out[f"sit_{s}_bacc"] = balanced_accuracy(pred[where], label[where]) if k else float("nan")
    return out


# ---- Plans ------------------------------------------------------------------------------------
def default_entries():
    entries = [{"structure": s, "size": z, "data": "all"} for s in M.STRUCTURES for z in M.SIZES]
    entries += [{"structure": s, "size": "100k", "data": d} for s in ("slots", "attn") for d in ("30k", "100k", "300k")]
    return entries


TRAIN_DEFAULTS = {"labels": "tree", "batch": 512, "lr": {"mlp": 1e-3, "slots": 1e-3, "attn": 5e-4}, "warmup": 0.03,
                  "max_weight": 10, "max_samples": 3_000_000, "min_epochs": 4, "max_epochs": 100, "patience": 3,
                  "val_share": 0.1, "seed": 1, "jobs": 4, "threads": 2}
PLANS = {
    # The full stage-A sweep (docs/40): 3 structures x 5 sizes on all the training decisions, data
    # scaling for slots and attn at 100k, closed loop for every entry.
    "default": {
        "collect": {"decisions": 600_000, "workers": 8, "scenarios": "0,1,2,4", "episode_s": 300, "seed": 1,
                    "heldout_share": 0.2, "split_seed": 7},
        "train": dict(TRAIN_DEFAULTS),
        "entries": default_entries(),
        "eval": {"scenarios": "0,1,2,3,4", "seeds": 4, "minutes": 5, "workers": 8, "latency_calls": 1000,
                 "baselines": ["tree", "idm_mobil", "keep"]},
    },
    # A tiny end-to-end run of every step.
    "smoke": {
        "collect": {"decisions": 4000, "workers": 8, "scenarios": "0,1,2,4", "episode_s": 60, "seed": 1,
                    "heldout_share": 0.2, "split_seed": 7},
        "train": dict(TRAIN_DEFAULTS, max_samples=1, min_epochs=2, max_epochs=2, patience=0, jobs=3, threads=2),
        "entries": [{"structure": s, "size": z, "data": "all"} for s in ("slots", "attn") for z in ("10k", "30k")]
                   + [{"structure": "mlp", "size": "10k", "data": "all"}, {"structure": "attn", "size": "10k", "data": "1k"}],
        "eval": {"scenarios": "0,1,2,3,4", "seeds": 1, "minutes": 0.5, "workers": 8, "latency_calls": 1000,
                 "baselines": ["tree", "idm_mobil", "keep"]},
    },
}


def entry_name(e):
    return f"{e['structure']}-{e['size']}-{e['data']}"


def parse_count(text):
    """'30k' -> 30000, '1m' -> 1000000, 'all' -> None."""
    text = str(text).lower()
    if text == "all":
        return None
    for suffix, scale in (("k", 1_000), ("m", 1_000_000)):
        if text.endswith(suffix):
            return int(float(text[:-1]) * scale)
    return int(text)


def load_plan(run, name=None):
    """name: a built-in plan, a JSON file, or None for <run>/plan.json (else default)."""
    stored = pathlib.Path(run) / "plan.json" if run else None
    if name is None:
        if stored and stored.exists():
            return json.loads(stored.read_text())
        name = "default"
    if name in PLANS:
        plan = json.loads(json.dumps(PLANS[name]))
        plan["name"] = name
        return plan
    return json.loads(pathlib.Path(name).read_text())


def write_json(path, data):
    """Atomically (a finished entry is a complete file)."""
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", newline="\n") as f:
        json.dump(data, f, indent=1, default=float)
    os.replace(tmp, path)


def lower_priority():
    from vecenv import lower_priority as lp
    lp()


# ---- Data -------------------------------------------------------------------------------------
ARRAYS = ("obs", "mask", "action", "tree_action", "idm_action", "episode")


def load_data(run):
    return {k: np.load(pathlib.Path(run) / "data" / f"{k}.npy", mmap_mode="r") for k in ARRAYS}


def heldout_split(episode, share, seed):
    """Held-out episode ids: a seeded share of the episodes (at least one)."""
    eps = np.unique(episode)
    k = max(1, int(round(len(eps) * share)))
    return np.sort(np.random.default_rng(seed).choice(eps, size=k, replace=False))


def subset_indices(episode, heldout_eps, size, seed):
    """Indices of up to size training decisions (None: all): the episodes not held out in a fixed
    seeded order, each in time order, cut at size. A smaller size is a prefix of a larger one."""
    episode = np.asarray(episode)
    pool = np.flatnonzero(~np.isin(episode, heldout_eps))
    order = np.random.default_rng(seed).permutation(np.unique(episode[pool]))
    rank = np.empty(int(episode.max()) + 1, dtype=np.int64)
    rank[order] = np.arange(len(order))
    pool = pool[np.lexsort((pool, rank[episode[pool]]))]
    return pool if size is None else pool[:size]


def split_by_episode(episode, share, seed):
    """(fit, val) boolean masks over episode: a seeded share of its episodes for validation; no
    validation with fewer than two episodes."""
    eps = np.unique(episode)
    if len(eps) < 2 or share <= 0:
        return np.ones(len(episode), bool), np.zeros(len(episode), bool)
    k = min(len(eps) - 1, max(1, int(round(len(eps) * share))))
    val = np.isin(episode, np.random.default_rng(seed).choice(eps, size=k, replace=False))
    return ~val, val


def epochs_for(n, tcfg):
    return int(min(tcfg["max_epochs"], max(tcfg["min_epochs"], math.ceil(tcfg["max_samples"] / max(1, n)))))


def lr_for(structure, tcfg):
    lr = tcfg["lr"]
    return lr[structure] if isinstance(lr, dict) else float(lr)


# ---- collect ----------------------------------------------------------------------------------
def cmd_collect(args):
    import bc
    run = pathlib.Path(args.run)
    plan = load_plan(None, args.plan) if args.plan else load_plan(run)
    cc = dict(plan["collect"])
    for key in ("decisions", "workers"):
        if getattr(args, key):
            cc[key] = getattr(args, key)
    plan["collect"] = cc
    if (run / "split.json").exists() and not args.force:
        print(f"{run}: already collected (split.json); --force collects again")
        return
    run.mkdir(parents=True, exist_ok=True)
    write_json(run / "plan.json", plan)
    ns = argparse.Namespace(decisions=cc["decisions"], workers=cc["workers"], scenarios=cc["scenarios"], episode_s=cc["episode_s"],
                            seed=cc["seed"], actions="lane", mix_idm=True, priority=args.priority, out=str(run / "demos.npz"))
    start = time.perf_counter()
    bc.collect(ns)
    wall = time.perf_counter() - start
    d = np.load(run / "demos.npz")
    (run / "data").mkdir(exist_ok=True)
    for k in ARRAYS:
        np.save(run / "data" / f"{k}.npy", d[k])
    held = heldout_split(d["episode"], cc["heldout_share"], cc["split_seed"])
    is_held = np.isin(d["episode"], held)
    n = len(d["episode"])
    write_json(run / "split.json", {"heldout_episodes": held.tolist(), "heldout_share": cc["heldout_share"], "seed": cc["split_seed"],
                                    "episodes": int(len(np.unique(d["episode"]))), "heldout_decisions": int(is_held.sum()),
                                    "train_decisions": int(n - is_held.sum())})
    write_json(run / "collect.json", {"decisions": n, "wall_s": wall, "workers": cc["workers"], "decisions_per_s": n / wall,
                                      "priority": args.priority})
    print(f"held out {len(held)} of {len(np.unique(d['episode']))} episodes ({int(is_held.sum())} decisions); "
          f"training pool {int(n - is_held.sum())} decisions; {n / wall:.0f} decisions/s with {cc['workers']} workers")


# ---- train ------------------------------------------------------------------------------------
def _init_worker(threads, priority):
    if priority != "normal":
        lower_priority()
    import torch
    torch.set_num_threads(threads)


def train_entry(run, entry, tcfg, device="auto"):
    """One behavior-cloning entry; writes model.pt, train.log and (last) train.json. device: auto
    (the GPU when CUDA works, else the CPU; a CUDA error part way trains again on the CPU), cuda
    or cpu (devices.py). train.json records where it ran ("device")."""
    import torch
    import bc
    run = pathlib.Path(run)
    name = entry_name(entry)
    out = run / "entries" / name
    if (out / "train.json").exists():
        return name, "skipped"
    out.mkdir(parents=True, exist_ok=True)
    d = load_data(run)
    split = json.loads((run / "split.json").read_text())
    held = np.array(split["heldout_episodes"])
    idx = subset_indices(d["episode"], held, parse_count(entry["data"]), tcfg["seed"])
    episode = np.asarray(d["episode"][idx])
    obs = np.asarray(d["obs"][idx], dtype=np.float32)
    mask = C.apply_action_set(np.asarray(d["mask"][idx]), "lane")
    labels = bc.make_labels({"action": d["action"][idx], "tree_action": d["tree_action"][idx]}, tcfg["labels"], mask)
    fit_m, val_m = split_by_episode(episode, tcfg["val_share"], tcfg["seed"] + 1)
    epochs = epochs_for(int(fit_m.sum()), tcfg)
    torch.manual_seed(tcfg["seed"])
    net = M.build(entry["structure"], entry["size"])
    log_f = open(out / "train.log", "w", newline="\n")

    def log(text):
        log_f.write(text + "\n")
        log_f.flush()

    dev = D.pick(device, log)
    log(f"{name}: {M.actor_parameter_count(net)} actor parameters ({M.parameter_count(net)} with the critic), "
        f"{int(fit_m.sum())} fit + {int(val_m.sum())} validation decisions from {len(np.unique(episode))} episodes, "
        f"labels {tcfg['labels']}, {epochs} epochs at most, threads {torch.get_num_threads()}, device {D.describe(dev)}")
    val = (obs[val_m], mask[val_m], labels[val_m]) if val_m.any() else None
    fit_obs = obs[fit_m]
    del obs   # one copy of the observations in memory, not two
    result = bc.fit(net, fit_obs, mask[fit_m], labels[fit_m], epochs=epochs, batch=tcfg["batch"], lr=lr_for(entry["structure"], tcfg),
                    max_weight=tcfg["max_weight"], warmup=tcfg["warmup"], val=val, patience=tcfg["patience"], log=log, log_every=1,
                    device=dev, cpu_fallback=device == "auto")
    log(f"trained on {result['device']} in {result['wall_s']:.0f} s")
    log_f.close()
    M.save(out / "model.pt", net, action_set="lane", kind="sweep", entry=entry, labels=tcfg["labels"], device=result["device"])
    best = result["history"][result["best_epoch"] - 1]
    write_json(out / "train.json", {**entry, "name": name, "labels": tcfg["labels"], "params_actor": M.actor_parameter_count(net),
                                    "params_total": M.parameter_count(net), "n_fit": int(fit_m.sum()), "n_val": int(val_m.sum()),
                                    "episodes": int(len(np.unique(episode))), "threads": torch.get_num_threads(),
                                    "torch": torch.__version__, "device_name": D.name(result["device"]),
                                    "val_loss": best.get("val_loss"), "val_bacc": best.get("val_bacc"),
                                    **{k: v for k, v in result.items() if k != "class_weights"}, "class_weights": result["class_weights"]})
    return name, (f"{result['wall_s']:.0f} s on {result['device']}{' (CUDA failed, trained again on the CPU)' if 'fallback' in result else ''}, "
                  f"{result['epochs_run']} epochs (best {result['best_epoch']}), val bacc {best.get('val_bacc')}")


def cost_proxy(entry, n_train):
    """Relative training cost (for longest-first ordering without measured rates)."""
    net = M.build(entry["structure"], entry["size"])
    per = M.actor_parameter_count(net) * (M.SLOT_COUNT + 1 if entry["structure"] == "attn" else 6 if entry["structure"] == "slots" else 1)
    return per * n_train


def selected(entries, only):
    if not only:
        return entries
    import fnmatch
    pats = only.split(",")
    return [e for e in entries if any(fnmatch.fnmatch(entry_name(e), p) for p in pats)]


def cmd_train(args):
    run = pathlib.Path(args.run)
    plan = load_plan(run, args.plan)
    tcfg = dict(plan["train"])
    jobs, threads = args.jobs or tcfg["jobs"], args.threads or tcfg["threads"]
    split = json.loads((run / "split.json").read_text())
    pool_n = split["train_decisions"]
    todo = [e for e in selected(plan["entries"], args.only) if not (run / "entries" / entry_name(e) / "train.json").exists()]
    done = len(selected(plan["entries"], args.only)) - len(todo)

    def n_of(e):
        n = parse_count(e["data"])
        return pool_n if n is None else min(n, pool_n)

    todo.sort(key=lambda e: -cost_proxy(e, epochs_for(n_of(e), tcfg) * n_of(e)))
    print(f"{len(todo)} entries to train ({done} done), {jobs} at a time x {threads} threads, priority {args.priority}, "
          f"device {args.device}, python {sys.executable}")
    start = time.perf_counter()
    with cf.ProcessPoolExecutor(max_workers=jobs, mp_context=mp.get_context("spawn"), initializer=_init_worker,
                                initargs=(threads, args.priority)) as ex:
        futures = {ex.submit(train_entry, str(run), e, tcfg, args.device): entry_name(e) for e in todo}
        for f in cf.as_completed(futures):
            try:
                name, note = f.result()
                print(f"[{time.perf_counter() - start:6.0f} s] {name}: {note}", flush=True)
            except Exception as exc:  # one failed entry does not stop the others
                print(f"[{time.perf_counter() - start:6.0f} s] {futures[f]}: FAILED {exc!r}", flush=True)
    print(f"train: {time.perf_counter() - start:.0f} s")


# ---- eval -------------------------------------------------------------------------------------
def heldout_arrays(run, labels_kind):
    import bc
    d = load_data(run)
    held = np.array(json.loads((pathlib.Path(run) / "split.json").read_text())["heldout_episodes"])
    idx = np.flatnonzero(np.isin(d["episode"], held))
    obs = np.asarray(d["obs"][idx], dtype=np.float32)
    mask = C.apply_action_set(np.asarray(d["mask"][idx]), "lane")
    labels = bc.make_labels({"action": d["action"][idx], "tree_action": d["tree_action"][idx]}, labels_kind, mask)
    tree = bc.make_labels({"action": d["action"][idx], "tree_action": d["tree_action"][idx]}, "tree", mask)
    idm = np.asarray(d["idm_action"][idx])
    idm = np.where(mask[np.arange(len(idm)), idm], idm, C.KEEP)
    return obs, mask, labels, tree, idm


def open_loop_entry(run, name, device="auto"):
    import bc
    out = pathlib.Path(run) / "entries" / name
    if (out / "open_loop.json").exists():
        return name, "skipped"
    info = json.loads((out / "train.json").read_text())
    net, _ = M.load(out / "model.pt")
    obs, mask, labels, tree, _ = heldout_arrays(run, info["labels"])
    dev = D.pick(device)
    start = time.perf_counter()
    try:
        pred = bc.predict(net.to(dev), obs, mask)
    except Exception as exc:
        if not (device == "auto" and dev.type == "cuda" and D.is_cuda_error(exc)):
            raise
        print(f"open loop {name}: CUDA failed ({D.short(exc)}); predicting on the CPU", flush=True)
        D.release()
        dev = D.pick("cpu")
        pred = bc.predict(net.to(dev), obs, mask)
    wall = time.perf_counter() - start
    result = open_loop_metrics(pred, labels, situations(obs))
    result.update({"labels": info["labels"], "agree_tree": float((pred == tree).mean()), "bacc_tree": balanced_accuracy(pred, tree),
                   "predict_s": wall, "predict_device": dev.type})
    write_json(out / "open_loop.json", result)
    return name, f"balanced accuracy {result['balanced_accuracy']:.4f}, accuracy {result['accuracy']:.4f}"


def open_loop_references(run, labels_kind):
    """IDM+MOBIL's stored wish and always keep on the held-out decisions."""
    obs, mask, labels, tree, idm = heldout_arrays(run, labels_kind)
    sit = situations(obs)
    return {"idm_mobil": open_loop_metrics(idm, labels, sit), "keep": open_loop_metrics(np.zeros_like(labels), labels, sit)}


def latency_entry(run, name, calls, threads=1):
    """ONNX export, parity (random and held-out inputs) and single-observation latency."""
    import onnxruntime as ort
    import export_onnx
    out = pathlib.Path(run) / "entries" / name
    if (out / "latency.json").exists():
        return name, "skipped"
    info = json.loads((out / "train.json").read_text())
    net, data = M.load(out / "model.pt")
    obs, mask, *_ = heldout_arrays(run, info["labels"])
    path = export_onnx.export(net, out / "policy.onnx", data["action_set"])
    pick = np.random.default_rng(0).choice(len(obs), size=min(512, len(obs)), replace=False)
    ok = export_onnx.parity(net, path, sim_samples=0, action_set=data["action_set"], extra=[(obs[pick], mask[pick].astype(np.float32))])
    so = ort.SessionOptions()
    so.intra_op_num_threads = threads
    so.inter_op_num_threads = 1
    so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    session = ort.InferenceSession(str(path), so, providers=["CPUExecutionProvider"])
    feeds = [{C.ONNX_OBS: obs[i:i + 1], C.ONNX_MASK: mask[i:i + 1].astype(np.float32)} for i in pick[:64]]
    for k in range(50):
        session.run([C.ONNX_LOGITS], feeds[k % len(feeds)])
    times = np.empty(calls)
    for k in range(calls):
        t = time.perf_counter_ns()
        session.run([C.ONNX_LOGITS], feeds[k % len(feeds)])
        times[k] = (time.perf_counter_ns() - t) / 1000
    result = {"parity": bool(ok), "onnx_kib": path.stat().st_size / 1024, "calls": calls, "threads": threads,
              "median_us": float(np.median(times)), "p99_us": float(np.percentile(times, 99)), "mean_us": float(times.mean()),
              "min_us": float(times.min())}
    write_json(out / "latency.json", result)
    return name, f"parity {'PASS' if ok else 'FAIL'}, median {result['median_us']:.0f} us, p99 {result['p99_us']:.0f} us"


def _closed_job(job):
    import evaluate
    kind, name, inner = job
    return kind, name, (evaluate.shadow_episode(inner) if kind == "shadow" else evaluate.run_episode(inner))


DRIVE_MEAN = ("distance_km", "mean_kmh", "lane_changes", "out_of_right_pct", "keep_right_s", "signal_idle_s", "return")


def closed_summary(drive, shadow):
    out = {"episodes": len(drive)}
    for k in DRIVE_MEAN:
        out[k] = float(np.mean([r[k] for r in drive]))
    out["min_ttc_s"] = float(min(r["min_ttc_s"] for r in drive))
    out["collisions"] = int(sum(r["collision"] for r in drive))
    out["offroad"] = int(sum(r["offroad"] for r in drive))
    if shadow:
        conf = sum(np.array([int(v) for v in r["confusion"].split()]).reshape(C.ACTION_COUNT, C.ACTION_COUNT) for r in shadow)
        n = int(conf.sum())
        out["shadow_decisions"] = n
        out["shadow_agree"] = float(np.trace(conf)) / max(1, n)
        recalls = [conf[a, a] / conf[a].sum() for a in C.LANE_ACTIONS if conf[a].sum()]
        out["shadow_bacc"] = float(np.mean(recalls)) if recalls else float("nan")
        for a in (C.CHANGE_LEFT, C.CHANGE_RIGHT):
            out[f"shadow_{C.ACTIONS[a]}_recall"] = float(conf[a, a] / conf[a].sum()) if conf[a].sum() else float("nan")
            out[f"shadow_{C.ACTIONS[a]}_precision"] = float(conf[a, a] / conf[:, a].sum()) if conf[:, a].sum() else float("nan")
        out["shadow_confusion"] = conf.tolist()
    return out


def write_rows(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def closed_loop(run, names, ecfg, workers, priority):
    run = pathlib.Path(run)
    scenarios = [int(s) for s in str(ecfg["scenarios"]).split(",")]
    episode_s = ecfg["minutes"] * 60
    seeds = [1000 + k for k in range(ecfg["seeds"])]
    jobs, expected = [], {}
    for name in names:
        out = run / "entries" / name
        if (out / "closed.json").exists():
            continue
        path = str((out / "model.pt").resolve())
        for s in scenarios:
            for seed in seeds:
                jobs.append(("drive", name, ("ckpt:" + path, name, s, seed, episode_s, False, {}, priority, "lane")))
                jobs.append(("shadow", name, (path, name, s, seed, episode_s, {}, priority, "lane")))
        expected[name] = 2 * len(scenarios) * len(seeds)
    base = run / "baselines"
    if not (base / "closed.json").exists():
        for policy in ecfg["baselines"]:
            for s in scenarios:
                for seed in seeds:
                    jobs.append(("base", "baselines", (policy, policy, s, seed, episode_s, False, {}, priority, "lane")))
        expected["baselines"] = len(ecfg["baselines"]) * len(scenarios) * len(seeds)
    if not jobs:
        print("closed loop: all done")
        return
    print(f"closed loop: {len(jobs)} episodes ({len(scenarios)} scenarios x {len(seeds)} seeds x {ecfg['minutes']} min) "
          f"on {workers} workers", flush=True)
    rows = {k: [] for k in expected}
    start = time.perf_counter()
    decisions = 0
    with mp.get_context("spawn").Pool(workers) as pool:
        for kind, name, row in pool.imap_unordered(_closed_job, jobs, chunksize=1):
            rows[name].append((kind, row))
            decisions += int(row.get("decisions", round(row.get("time_s", 0))))
            if len(rows[name]) == expected[name]:
                if name == "baselines":
                    base.mkdir(parents=True, exist_ok=True)
                    drive = [r for _, r in rows[name]]
                    write_rows(base / "closed_episodes.csv", drive)
                    write_json(base / "closed.json", {p: closed_summary([r for r in drive if r["policy"] == p], [])
                                                      for p in ecfg["baselines"]})
                else:
                    out = run / "entries" / name
                    drive = [r for k, r in rows[name] if k == "drive"]
                    shadow = [r for k, r in rows[name] if k == "shadow"]
                    write_rows(out / "closed_episodes.csv", drive)
                    write_rows(out / "shadow_episodes.csv", shadow)
                    write_json(out / "closed.json", closed_summary(drive, shadow))
                print(f"[{time.perf_counter() - start:6.0f} s] closed loop {name}: done", flush=True)
    wall = time.perf_counter() - start
    write_json(run / "closed_rate.json", {"episodes": len(jobs), "decisions": decisions, "wall_s": wall, "workers": workers,
                                          "decisions_per_s_per_worker": decisions / wall / workers})
    print(f"closed loop: {decisions} decisions in {wall:.0f} s ({decisions / wall / workers:.0f}/s per worker)")


def cmd_eval(args):
    run = pathlib.Path(args.run)
    plan = load_plan(run, args.plan)
    ecfg = dict(plan["eval"])
    for key in ("seeds", "minutes"):
        if getattr(args, key):
            ecfg[key] = getattr(args, key)
    workers = args.workers or ecfg["workers"]
    jobs, threads = args.jobs or plan["train"]["jobs"], args.threads or plan["train"]["threads"]
    names = [entry_name(e) for e in selected(plan["entries"], args.only) if (run / "entries" / entry_name(e) / "model.pt").exists()
             and (run / "entries" / entry_name(e) / "train.json").exists()]
    print(f"eval: {len(names)} trained entries; open loop on device {args.device}; latency (onnxruntime) and closed loop "
          "(one observation at a time) on the CPU")
    start = time.perf_counter()
    if not args.skip_open:
        with cf.ProcessPoolExecutor(max_workers=jobs, mp_context=mp.get_context("spawn"), initializer=_init_worker,
                                    initargs=(threads, args.priority)) as ex:
            for f in cf.as_completed([ex.submit(open_loop_entry, str(run), n, args.device) for n in names]):
                name, note = f.result()
                print(f"[{time.perf_counter() - start:6.0f} s] open loop {name}: {note}", flush=True)
        ref = run / "open_loop_references.json"
        if not ref.exists():
            write_json(ref, open_loop_references(run, plan["train"]["labels"]))
    if not args.skip_latency:
        # In this process, one at a time, nothing else of ours running.
        import torch
        torch.set_num_threads(1)
        for n in names:
            name, note = latency_entry(run, n, ecfg["latency_calls"])
            print(f"[{time.perf_counter() - start:6.0f} s] latency {name}: {note}", flush=True)
    if not args.skip_closed:
        closed_loop(run, names, ecfg, workers, args.priority)
    print(f"eval: {time.perf_counter() - start:.0f} s")


# ---- report -----------------------------------------------------------------------------------
def read_json(path):
    path = pathlib.Path(path)
    return json.loads(path.read_text()) if path.exists() else {}


def collect_rows(run, plan):
    run = pathlib.Path(run)
    rows = []
    for e in plan["entries"]:
        name = entry_name(e)
        out = run / "entries" / name
        tr = read_json(out / "train.json")
        if not tr:
            continue
        # train.json before the device field (2026-12-01): trained with the CPU-only torch build.
        row = {"entry": name, "structure": e["structure"], "size": e["size"], "data": e["data"], "labels": tr.get("labels"),
               "n_fit": tr.get("n_fit"), "params_actor": tr.get("params_actor"), "params_total": tr.get("params_total"),
               "epochs_run": tr.get("epochs_run"), "best_epoch": tr.get("best_epoch"), "train_device": tr.get("device", "cpu"),
               "train_fallback": tr.get("fallback", ""), "train_s": tr.get("wall_s"),
               "train_samples_per_s": tr.get("samples_per_s"), "val_bacc": tr.get("val_bacc")}
        row.update({f"ol_{k}": v for k, v in read_json(out / "open_loop.json").items() if not isinstance(v, (list, dict, str))})
        row.update({f"cl_{k}": v for k, v in read_json(out / "closed.json").items() if not isinstance(v, (list, dict, str))})
        row.update({f"lat_{k}": v for k, v in read_json(out / "latency.json").items()})
        rows.append(row)
    refs = read_json(run / "open_loop_references.json")
    base = read_json(run / "baselines" / "closed.json")
    for policy in dict.fromkeys(list(base) + list(refs)):
        row = {"entry": policy, "structure": "reference"}
        row.update({f"ol_{k}": v for k, v in refs.get(policy, {}).items()})
        row.update({f"cl_{k}": v for k, v in base.get(policy, {}).items() if not isinstance(v, (list, dict, str))})
        rows.append(row)
    return rows


def fmt(v, digits=3):
    if v is None or v == "" or (isinstance(v, float) and math.isnan(v)):
        return "-"
    if isinstance(v, float):
        return f"{v:.{digits}f}"
    return str(v)


def markdown(rows):
    sits = " | ".join(SITUATIONS)
    lines = [f"| entry | actor params | fit decisions | trained on, s | bacc | acc | left R/P | right R/P | {sits} | CL return | CL out of right % | CL lane changes | CL collisions | shadow agree | shadow bacc | latency median/p99 us |",
             "|" + "---|" * (15 + len(SITUATIONS))]
    for r in rows:
        sit = " | ".join(f"{fmt(r.get(f'ol_sit_{s}_acc'))} ({r.get(f'ol_sit_{s}_n', '-')})" for s in SITUATIONS)
        lat = f"{fmt(r.get('lat_median_us'), 0)} / {fmt(r.get('lat_p99_us'), 0)}" if r.get("lat_median_us") is not None else "-"
        trained = (f"{r['train_device']}{'*' if r.get('train_fallback') else ''} {fmt(r.get('train_s'), 0)}"
                   if r.get("train_device") else "-")
        lines.append(f"| {r['entry']} | {r.get('params_actor', '-')} | {r.get('n_fit', '-')} | {trained} | {fmt(r.get('ol_balanced_accuracy'))} | "
                     f"{fmt(r.get('ol_accuracy'))} | {fmt(r.get('ol_change_left_recall'), 2)}/{fmt(r.get('ol_change_left_precision'), 2)} | "
                     f"{fmt(r.get('ol_change_right_recall'), 2)}/{fmt(r.get('ol_change_right_precision'), 2)} | {sit} | "
                     f"{fmt(r.get('cl_return'), 1)} | {fmt(r.get('cl_out_of_right_pct'), 0)} | {fmt(r.get('cl_lane_changes'), 1)} | "
                     f"{fmt(r.get('cl_collisions'))} | {fmt(r.get('cl_shadow_agree'))} | {fmt(r.get('cl_shadow_bacc'))} | {lat} |")
    return "\n".join(lines)


# The reference palette's first three categorical slots (validated all-pairs, light surface), one
# marker shape per structure as a second encoding; ink and hairline grid in text and grid greys.
COLORS = {"mlp": "#257de0", "slots": "#f47230", "attn": "#00b894"}
MARKERS = {"mlp": "o", "slots": "s", "attn": "^"}
INK, INK2, GRID = "#191919", "#666666", "#e7e7e7"


def _count_label(v, _=None):
    return f"{v / 1e6:g}M" if v >= 1e6 else f"{v / 1e3:g}k" if v >= 1e3 else f"{v:g}"


def _style(ax, xlabel, ylabel, title, logx=True):
    if logx:
        from matplotlib.ticker import FixedLocator, FuncFormatter, NullFormatter
        ax.set_xscale("log")
        ax.xaxis.set_major_locator(FixedLocator([1e3, 3e3, 1e4, 3e4, 1e5, 3e5, 1e6, 3e6]))
        ax.xaxis.set_major_formatter(FuncFormatter(_count_label))
        ax.xaxis.set_minor_formatter(NullFormatter())
    ax.set_xlabel(xlabel, color=INK2)
    ax.set_ylabel(ylabel, color=INK2)
    ax.set_title(title, color=INK, fontsize=10, loc="left")
    ax.grid(True, color=GRID, linewidth=1, linestyle="-")
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=8)


def _series(ax, rows, key, x="params_actor", label=True):
    drawn = False
    for s in M.STRUCTURES:
        pts = sorted((r[x], r[key]) for r in rows if r["structure"] == s and r.get(key) is not None
                     and not (isinstance(r.get(key), float) and math.isnan(r[key])) and r.get(x))
        if pts:
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color=COLORS[s], marker=MARKERS[s], markersize=6, linewidth=2, solid_capstyle="round",
                    markeredgecolor="white", markeredgewidth=1.5, label=s if label else None)
            drawn = True
    return drawn


def _reference(ax, refs, key):
    for policy, style in (("tree", "--"), ("idm_mobil", ":")):
        v = refs.get(policy, {}).get(key)
        if v is not None and not (isinstance(v, float) and math.isnan(v)):
            ax.axhline(v, color=INK2, linewidth=1, linestyle=style, label=policy)


def plots(rows, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out.mkdir(parents=True, exist_ok=True)
    full = [r for r in rows if r.get("data") == "all"]
    refs = {r["entry"]: {k[3:]: v for k, v in r.items() if k.startswith("cl_") or k.startswith("ol_")}
            for r in rows if r["structure"] == "reference"}
    made = []
    plt.rcParams.update({"font.size": 9, "axes.facecolor": "white", "figure.facecolor": "white"})

    fig, ax = plt.subplots(figsize=(6, 4))
    _series(ax, full, "ol_balanced_accuracy")
    if "idm_mobil" in refs and refs["idm_mobil"].get("balanced_accuracy") is not None:
        ax.axhline(refs["idm_mobil"]["balanced_accuracy"], color=INK2, linewidth=1, linestyle=":", label="idm_mobil (stored wish)")
    _style(ax, "actor parameters", "balanced accuracy (held out)", "Size vs balanced accuracy, all training decisions")
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "size_vs_balanced_accuracy.png", dpi=130)
    plt.close(fig)
    made.append("size_vs_balanced_accuracy.png")

    fig, axes = plt.subplots(2, 3, figsize=(11, 6.5), sharex=True)
    for ax, s in zip(axes.ravel(), SITUATIONS):
        n = max([r.get(f"ol_sit_{s}_n") or 0 for r in full] or [0])
        if not _series(ax, full, f"ol_sit_{s}_acc", label=(s == SITUATIONS[0])):
            ax.text(0.5, 0.5, "no decisions in this situation", transform=ax.transAxes, ha="center", va="center", color=INK2)
        _style(ax, "actor parameters", "accuracy", f"{s} (n = {n})")
    fig.legend(*axes.ravel()[0].get_legend_handles_labels(), loc="upper right", frameon=False, fontsize=8)
    fig.suptitle("Size vs accuracy per situation (held out)", x=0.01, ha="left", color=INK, fontsize=11)
    fig.tight_layout(rect=(0, 0, 0.93, 0.95))
    fig.savefig(out / "size_vs_situations.png", dpi=130)
    plt.close(fig)
    made.append("size_vs_situations.png")

    fig, axes = plt.subplots(2, 2, figsize=(10, 6.5), sharex=True)
    panels = (("cl_return", "return", "Return per episode"), ("cl_out_of_right_pct", "out_of_right_pct", "Out of the rightmost lane %"),
              ("cl_lane_changes", "lane_changes", "Lane changes per episode"), ("cl_shadow_agree", None, "Shadow-mode agreement with the tree"))
    for ax, (key, ref_key, title) in zip(axes.ravel(), panels):
        _series(ax, full, key)
        if ref_key:
            _reference(ax, refs, ref_key)
        _style(ax, "actor parameters", "", title)
    fig.legend(*axes.ravel()[0].get_legend_handles_labels(), loc="upper right", frameon=False, fontsize=8)
    fig.suptitle("Size vs closed loop (the network drives); shadow mode: the tree drives, the network decides",
                 x=0.01, ha="left", color=INK, fontsize=11)
    fig.tight_layout(rect=(0, 0, 0.9, 0.95))
    fig.savefig(out / "size_vs_closed_loop.png", dpi=130)
    plt.close(fig)
    made.append("size_vs_closed_loop.png")

    fig, ax = plt.subplots(figsize=(6, 4))
    _series(ax, full, "lat_median_us")
    for s in M.STRUCTURES:
        pts = sorted((r["params_actor"], r["lat_p99_us"]) for r in full if r["structure"] == s and r.get("lat_p99_us"))
        if pts:
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color=COLORS[s], linewidth=1, linestyle="--", marker=MARKERS[s], markersize=4, markerfacecolor="white")
    from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter
    ax.set_yscale("log")
    ax.yaxis.set_major_locator(LogLocator(base=10, subs=(1.0, 2.0, 5.0)))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    ax.yaxis.set_minor_formatter(NullFormatter())
    _style(ax, "actor parameters", "us per call, solid median, dashed p99", "Latency: ONNX Runtime CPU, 1 thread, one observation")
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "size_vs_latency.png", dpi=130)
    plt.close(fig)
    made.append("size_vs_latency.png")

    scaling = {}
    for r in rows:
        if r["structure"] in M.STRUCTURES and r.get("n_fit"):
            scaling.setdefault((r["structure"], r["size"]), []).append(r)
    scaling = {k: v for k, v in scaling.items() if len(v) > 1}
    if scaling:
        fig, ax = plt.subplots(figsize=(6, 4))
        for (s, z), group in sorted(scaling.items()):
            pts = sorted((r["n_fit"], r["ol_balanced_accuracy"]) for r in group if r.get("ol_balanced_accuracy") is not None)
            if pts:
                xs, ys = zip(*pts)
                ax.plot(xs, ys, color=COLORS[s], marker=MARKERS[s], markersize=6, linewidth=2, markeredgecolor="white",
                        markeredgewidth=1.5, label=f"{s} {z}")
        _style(ax, "training decisions (fit split)", "balanced accuracy (held out)", "Data size vs balanced accuracy")
        ax.legend(frameon=False, fontsize=8)
        fig.tight_layout()
        fig.savefig(out / "data_vs_balanced_accuracy.png", dpi=130)
        plt.close(fig)
        made.append("data_vs_balanced_accuracy.png")
    return made


def cmd_report(args):
    run = pathlib.Path(args.run)
    plan = load_plan(run, args.plan)
    rows = collect_rows(run, plan)
    out = run / "report"
    out.mkdir(parents=True, exist_ok=True)
    write_rows(out / "results.csv", rows)
    table = markdown(rows)
    split = read_json(run / "split.json")
    head = (f"# Stage A sweep: {run.name}\n\nPlan `{plan.get('name', '?')}`; held-out {split.get('heldout_decisions', '?')} decisions "
            f"({len(split.get('heldout_episodes', []))} episodes); labels {plan['train']['labels']}. Situation accuracy cells: "
            "accuracy (decisions). CL = closed loop (the network drives, means over episodes; collisions summed); shadow = the tree "
            "drives and the network decides. Reference rows: idm_mobil (open loop: its stored wish), keep, tree. "
            "Trained on: cpu or cuda and the training wall time in seconds (cpu*: CUDA failed part way and the entry was "
            "trained again on the CPU); the device changes rounding only (same initial weights and batch order), the "
            "wall times are not comparable across devices or with other trainings running at the same time.\n\n")
    (out / "results.md").write_text(head + table + "\n", encoding="utf-8", newline="\n")
    made = plots(rows, out)
    print(table)
    print(f"\n{len(rows)} rows: {out / 'results.csv'}, {out / 'results.md'}; plots: {', '.join(made)}")


# ---- plan and estimate --------------------------------------------------------------------------
def _bench_one(structure, size, batch, seconds, device="cpu"):
    """Training (forward, backward, Adam) and inference samples/s of one preset on random data:
    5 warm-up steps (the first ones are several times slower), then steps for at least seconds."""
    import torch
    import torch.nn.functional as F
    dev = D.pick(device)
    sync = torch.cuda.synchronize if dev.type == "cuda" else (lambda: None)
    torch.manual_seed(0)
    net = M.build(structure, size).to(dev)
    obs = torch.rand(batch, C.OBS_SIZE) * 2 - 1
    obs[:, C.OBS_VEHICLES_AT::C.OBS_SLOT] = (torch.rand(batch, M.SLOT_COUNT) > 0.4).float()
    obs = obs.to(dev)
    mask = torch.ones(batch, C.ACTION_COUNT, device=dev)
    target = torch.randint(0, 3, (batch,)).to(dev)
    opt = torch.optim.Adam(net.parameters(), lr=1e-4)

    def step():
        loss = F.cross_entropy(net.logits(obs, mask), target)
        opt.zero_grad()
        loss.backward()
        opt.step()

    for _ in range(5):
        step()
    sync()
    steps, start = 0, time.perf_counter()
    while steps < 5 or time.perf_counter() - start < seconds:
        step()
        steps += 1
    sync()
    train_rate = steps * batch / (time.perf_counter() - start)
    big, ones = torch.rand(4096, C.OBS_SIZE, device=dev), torch.ones(4096, C.ACTION_COUNT, device=dev)
    with torch.no_grad():
        net.logits(big, ones)
        sync()
        calls, start = 0, time.perf_counter()
        while calls < 2 or time.perf_counter() - start < seconds / 3:
            net.logits(big, ones)
            calls += 1
        sync()
    infer_rate = calls * 4096 / (time.perf_counter() - start)
    return structure, size, train_rate, infer_rate


# Rates on this PC (Ryzen 7 3700X, 8 cores / 16 threads, the game paused in the background, every
# process below normal priority), measured 2026-12-01 (runs/sweep_rates): collect with 8 workers and
# 300 s episodes, closed loop per worker with 3-minute episodes, training (batch 512, 4 at a time x
# 2 threads) and inference (batch 4096) per preset. --rates-from <run> and --measure replace them.
DEFAULT_RATES = {
    "collect_per_s": 229, "closed_per_s_per_worker": 30,
    "train": {"mlp-10k": 223150, "mlp-30k": 143610, "mlp-100k": 64300, "mlp-300k": 32100, "mlp-1m": 12300,
              "slots-10k": 39690, "slots-30k": 26510, "slots-100k": 16700, "slots-300k": 6180, "slots-1m": 2370,
              "attn-10k": 7260, "attn-30k": 3230, "attn-100k": 1690, "attn-300k": 820, "attn-1m": 320},
    "infer": {"mlp-10k": 1775460, "mlp-30k": 1047960, "mlp-100k": 369530, "mlp-300k": 105590, "mlp-1m": 34630,
              "slots-10k": 115070, "slots-30k": 121520, "slots-100k": 33830, "slots-300k": 25390, "slots-1m": 7680,
              "attn-10k": 14130, "attn-30k": 11440, "attn-100k": 3770, "attn-300k": 2330, "attn-1m": 1310},
}


def measure_train_rates(entries, tcfg, jobs, threads, priority, seconds=6, device="cpu"):
    """Every preset of the entries, jobs at a time (as train runs them)."""
    presets = sorted({(e["structure"], e["size"]) for e in entries})
    rates, infer = {}, {}
    with cf.ProcessPoolExecutor(max_workers=jobs, mp_context=mp.get_context("spawn"), initializer=_init_worker,
                                initargs=(threads, priority)) as ex:
        for f in cf.as_completed([ex.submit(_bench_one, s, z, tcfg["batch"], seconds, device) for s, z in presets]):
            s, z, tr, inf = f.result()
            rates[f"{s}-{z}"], infer[f"{s}-{z}"] = tr, inf
            print(f"  {s}-{z}: train {tr:.0f} samples/s, inference {inf:.0f} samples/s ({threads} threads, {jobs} at a time, "
                  f"device {device})", flush=True)
    return rates, infer


def lpt(times, slots):
    """Makespan of a longest-first schedule on slots parallel workers."""
    loads = [0.0] * max(1, slots)
    for t in sorted(times, reverse=True):
        loads[loads.index(min(loads))] += t
    return max(loads)


def estimate(plan, rates, jobs, threads, workers):
    cc, tcfg, ecfg = plan["collect"], plan["train"], plan["eval"]
    lines = []
    collect_s = cc["decisions"] / rates["collect_per_s"] if rates.get("collect_per_s") else float("nan")
    lines.append(f"collect: {cc['decisions']} decisions at {rates.get('collect_per_s') or float('nan'):.0f}/s -> {collect_s / 60:.0f} min")
    pool_n = int(cc["decisions"] * (1 - cc["heldout_share"]))
    held_n = cc["decisions"] - pool_n
    times = []
    for e in plan["entries"]:
        key = f"{e['structure']}-{e['size']}"
        n = parse_count(e["data"])
        n = pool_n if n is None else min(n, pool_n)
        n_fit = int(n * (1 - tcfg["val_share"]))
        epochs = epochs_for(n_fit, tcfg)
        rate, infer = rates["train"].get(key), rates["infer"].get(key)
        t = (epochs * n_fit / rate + epochs * (n - n_fit) / infer + 15) if rate and infer else float("nan")
        times.append(t)
        lines.append(f"  train {entry_name(e)}: {n_fit} fit decisions x {epochs} epochs at {rate or float('nan'):.0f}/s -> {t / 60:.1f} min (no early stop)")
    train_s = lpt(times, jobs)
    lines.append(f"train: {sum(times) / 3600:.2f} h of training, {jobs} at a time x {threads} threads -> {train_s / 3600:.2f} h (longest first; "
                 "an upper bound: early stopping ends some sooner)")
    open_s = sum(held_n / rates["infer"].get(f"{e['structure']}-{e['size']}", float("nan")) + 10 for e in plan["entries"]) / jobs
    latency_s = len(plan["entries"]) * (ecfg["latency_calls"] * 0.0005 + 8)
    n_scen = len(str(ecfg["scenarios"]).split(","))
    decisions = (2 * len(plan["entries"]) + len(ecfg["baselines"])) * n_scen * ecfg["seeds"] * ecfg["minutes"] * 60
    per = rates.get("closed_per_s_per_worker")
    closed_s = decisions / (per * workers) if per else float("nan")
    lines.append(f"eval: open loop {open_s / 60:.1f} min, export + latency {latency_s / 60:.1f} min, closed loop {decisions:.0f} decisions "
                 f"at {per or float('nan'):.0f}/s x {workers} workers -> {closed_s / 60:.0f} min")
    total = collect_s + train_s + open_s + latency_s + closed_s
    lines.append(f"total: about {total / 3600:.1f} h")
    return "\n".join(lines), total


def cmd_plan(args):
    plan = load_plan(None, args.plan or "default")
    tcfg = plan["train"]
    jobs, threads = args.jobs or tcfg["jobs"], args.threads or tcfg["threads"]
    workers = args.workers or plan["eval"]["workers"]
    print(f"plan {plan.get('name', args.plan)}: {len(plan['entries'])} entries")
    for e in plan["entries"]:
        net = M.build(e["structure"], e["size"])
        print(f"  {entry_name(e):18s} {M.actor_parameter_count(net):9d} actor parameters ({M.parameter_count(net)} with the critic), data {e['data']}")
    print("collect:", plan["collect"])
    print("train:", tcfg)
    print("eval:", plan["eval"])
    rates = json.loads(json.dumps(DEFAULT_RATES))
    if args.rates_from:
        src = pathlib.Path(args.rates_from)
        rates["collect_per_s"] = read_json(src / "collect.json").get("decisions_per_s", rates["collect_per_s"])
        rates["closed_per_s_per_worker"] = read_json(src / "closed_rate.json").get("decisions_per_s_per_worker", rates["closed_per_s_per_worker"])
        saved = read_json(src / "train_rates.json")
        rates["train"].update(saved.get("train", {}))
        rates["infer"].update(saved.get("infer", {}))
    if args.measure:
        print(f"measuring training throughput ({jobs} at a time x {threads} threads, batch {tcfg['batch']}, device {args.device}):")
        tr, inf = measure_train_rates(plan["entries"], tcfg, jobs, threads, args.priority, device=args.device)
        rates["train"].update(tr)
        rates["infer"].update(inf)
        if args.rates_from:
            write_json(pathlib.Path(args.rates_from) / "train_rates.json",
                       {"train": tr, "infer": inf, "jobs": jobs, "threads": threads, "device": args.device})
    text, _ = estimate(plan, rates, jobs, threads, workers)
    print("estimate:\n" + text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)

    def common(p, run=True):
        if run:
            p.add_argument("--run", required=True, help="the run folder, e.g. runs/sweep")
        p.add_argument("--plan", default=None, help="default, smoke or a JSON file (train, eval, report: default <run>/plan.json)")
        p.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
        return p

    c = common(sub.add_parser("collect"))
    c.add_argument("--decisions", type=int, default=0, help="override the plan's")
    c.add_argument("--workers", type=int, default=0, help="override the plan's")
    c.add_argument("--force", action="store_true")
    t = common(sub.add_parser("train"))
    t.add_argument("--jobs", type=int, default=0, help="trainings at a time (default: the plan's)")
    t.add_argument("--threads", type=int, default=0, help="torch threads per training (default: the plan's)")
    t.add_argument("--only", default="", help="comma-separated entry names or patterns, e.g. 'attn-*'")
    D.add_argument(t)
    e = common(sub.add_parser("eval"))
    D.add_argument(e, help="open loop: auto (the GPU when CUDA works, else the CPU), cuda or cpu; latency and closed loop stay on the CPU")
    e.add_argument("--jobs", type=int, default=0)
    e.add_argument("--threads", type=int, default=0)
    e.add_argument("--workers", type=int, default=0, help="closed-loop processes (default: the plan's)")
    e.add_argument("--seeds", type=int, default=0)
    e.add_argument("--minutes", type=float, default=0)
    e.add_argument("--only", default="")
    e.add_argument("--skip-open", action="store_true")
    e.add_argument("--skip-latency", action="store_true")
    e.add_argument("--skip-closed", action="store_true")
    common(sub.add_parser("report"))
    p = common(sub.add_parser("plan"), run=False)
    p.add_argument("--measure", action="store_true", help="measure training and inference throughput per preset (about a minute)")
    p.add_argument("--rates-from", default="", help="a run folder with collect.json, closed_rate.json (and train_rates.json)")
    p.add_argument("--jobs", type=int, default=0)
    p.add_argument("--threads", type=int, default=0)
    p.add_argument("--workers", type=int, default=0)
    D.add_argument(p, help="--measure on: auto (the GPU when CUDA works, else the CPU), cuda or cpu (DEFAULT_RATES are the CPU's)")
    args = ap.parse_args()
    if args.command != "plan" and args.priority != "normal":
        lower_priority()
    {"collect": cmd_collect, "train": cmd_train, "eval": cmd_eval, "report": cmd_report, "plan": cmd_plan}[args.command](args)


if __name__ == "__main__":
    main()
