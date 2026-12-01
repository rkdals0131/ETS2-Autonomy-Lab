"""Behavior cloning from the behavior tree, with IDM+MOBIL where the tree has no wish.

    python bc.py collect --decisions 60000 --workers 4 --actions lane --out runs/bc/demos.npz
    python bc.py train --data runs/bc/demos.npz --out runs/bc/bc.pt
    python bc.py train --data runs/bc/demos.npz --out runs/bc/attn.pt --structure attn --size 100k --labels tree

collect: the tree drives (policy behavior_tree). Each decision stores the observation and mask
before the step and a label for it, with the sustained action meaning of contract C2 (docs/38):
- the tree's wish in the step (Sim::teacher_action: the side its ChangeLane wanted at the step's
  first planner tick that wanted one), counting ticks in which its state machine is in Signal or
  WaitGap, and Idle, Done or Abort ticks that want a side; ticks in Execute (moving over) do not
  count (docs/38, 2026-12-01): the change finishes under keep, and a wish held to its end would
  start another change to the same side. This is the policy action that does what the tree did;
- where the tree wants nothing, what IDM+MOBIL would do at that observation (--mix-idm, on by
  default; asked before the step). The tree drives either way, so IDM+MOBIL's wishes label states
  but do not change the drive.
A label the mask forbids at that observation (the tree's wish came later in the second, when the
gap had opened) becomes keep; the counts are printed. The tree never changes speed or time gap,
so only keep, change_left and change_right occur. The file keeps both sources (tree_action,
idm_action) next to the mixed label (action), so train can choose (--labels).
The per-index minimum, maximum, mean and standard deviation of the observations are printed for
the ego and lead values and written to <out>.obs_stats.json (a check that the scales are sane).
train: cross entropy over the masked logits with class weights (changes are rarer than keep), a
split by episode for validation, cosine learning-rate decay, then accuracy, per-class recall and
precision, and the confusion matrix. --structure and --size pick the network (model.py; default
today's slots network); --labels mixed (default: the tree, IDM+MOBIL where it has none) or tree.
--device auto (default: the GPU when CUDA works, else the CPU; devices.py), cuda or cpu.
"""
import argparse
import json
import pathlib
import time

import numpy as np
import torch
import torch.nn.functional as F

import contract as C
import devices as D
import model as M
from vecenv import VecEnv


def obs_stats(obs):
    lo, hi, mean, std = obs.min(0), obs.max(0), obs.mean(0), obs.std(0)
    rows = []
    for i in range(C.OBS_SIZE):
        if i < C.OBS_VEHICLES_AT:
            name = C.OBS_NAMES[i]
        else:
            k = i - C.OBS_VEHICLES_AT
            lane, slot, value = k // (C.OBS_SLOTS_PER_LANE * C.OBS_SLOT), (k // C.OBS_SLOT) % C.OBS_SLOTS_PER_LANE, k % C.OBS_SLOT
            name = f"{('lane', 'left', 'right')[lane]}{'_ahead' if slot < 3 else '_behind'}{slot % 3}_" + \
                   ("valid", "rel_s", "rel_v", "length", "trailer")[value]
        rows.append({"index": i, "name": name, "min": round(float(lo[i]), 4), "max": round(float(hi[i]), 4),
                     "mean": round(float(mean[i]), 4), "std": round(float(std[i]), 4)})
    return rows


def print_stats(rows):
    print("observation scales (ego and lead; vehicle slots summarised):")
    for r in rows[:C.OBS_VEHICLES_AT]:
        print(f"  {r['index']:3d} {r['name']:20s} min {r['min']:8.3f} max {r['max']:8.3f} mean {r['mean']:8.3f} std {r['std']:7.3f}")
    slots = rows[C.OBS_VEHICLES_AT:]
    for v, label in enumerate(("valid", "rel_s", "rel_v", "length", "trailer")):
        vals = [r for r in slots if r["name"].endswith("_" + label)]
        print(f"  slots {label:8s} min {min(r['min'] for r in vals):8.3f} max {max(r['max'] for r in vals):8.3f}")
    wide = [r for r in rows if max(abs(r["min"]), abs(r["max"])) > 3]
    flat = [r["index"] for r in rows if r["std"] == 0]
    print(f"  values beyond +-3: {[(r['index'], r['name']) for r in wide] or 'none'}; constant indices: {flat}")


def collect(args):
    scenarios = [int(s) for s in args.scenarios.split(",")]
    obs_l, mask_l, act_l, tree_l, idm_l, ep_l = [], [], [], [], [], []
    episode_id = np.arange(args.workers)
    next_id = args.workers
    episodes = []
    start = time.perf_counter()
    with VecEnv(workers=args.workers, policy="behavior_tree", scenarios=scenarios, seed=args.seed, action_set=args.actions,
                episode_s=args.episode_s, priority=args.priority) as env:
        obs, mask = env.reset()
        while len(act_l) * args.workers < args.decisions:
            idm = env.idm_mobil_actions() if args.mix_idm else np.zeros(args.workers, dtype=int)
            obs2, mask2, reward, term, trunc, infos = env.step(np.zeros(args.workers, dtype=int))
            tree = np.array([i["teacher_action"] for i in infos])
            raw = np.where(tree != C.KEEP, tree, idm)
            label = np.where(mask[np.arange(args.workers), raw], raw, C.KEEP)
            obs_l.append(obs); mask_l.append(mask); act_l.append(label); tree_l.append(tree); idm_l.append(idm)
            ep_l.append(episode_id.copy())
            for w, info in enumerate(infos):
                if "episode" in info:
                    episodes.append(info["episode"])
                    episode_id[w] = next_id
                    next_id += 1
            obs, mask = obs2, mask2
    wall = time.perf_counter() - start
    data = dict(obs=np.concatenate(obs_l).astype(np.float32), mask=np.concatenate(mask_l).astype(bool),
                action=np.concatenate(act_l).astype(np.int64), tree_action=np.concatenate(tree_l).astype(np.int64),
                idm_action=np.concatenate(idm_l).astype(np.int64), episode=np.concatenate(ep_l).astype(np.int64))
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, **data)
    n = len(data["action"])
    tree, idm, action = data["tree_action"], data["idm_action"], data["action"]
    count = lambda a: {C.ACTIONS[k]: int(c) for k, c in enumerate(np.bincount(a, minlength=C.ACTION_COUNT)) if c}
    from_tree = tree != C.KEEP
    from_idm = (~from_tree) & (idm != C.KEEP)
    raw = np.where(from_tree, tree, idm)
    print(f"{n} decisions in {wall:.0f} s ({n / wall:.0f}/s, {args.workers} workers), {len(episodes)} finished episode(s)")
    print("labels:", count(action), "| tree wishes:", count(tree), "| IDM+MOBIL where the tree had none:", count(np.where(from_idm, idm, 0)))
    print(f"  labels from the tree {int((from_tree & (action == raw)).sum())}, from IDM+MOBIL {int((from_idm & (action == raw)).sum())}, "
          f"masked wishes relabelled keep {int((raw != action).sum())} (tree {int((from_tree & (raw != action)).sum())})")
    stats = obs_stats(data["obs"])
    print_stats(stats)
    with open(out.with_suffix(".json"), "w") as f:
        json.dump({"decisions": n, "wall_s": wall, "action_set": args.actions, "mix_idm": args.mix_idm,
                   "labels": count(action), "tree": count(tree), "episodes": episodes}, f, indent=1)
    with open(out.with_suffix(".obs_stats.json"), "w") as f:
        json.dump(stats, f, indent=1)


def report(net, obs, mask, action, title):
    pred = predict(net, obs, mask)
    acc = float((pred == action).mean())
    lines = [f"{title}: {len(action)} samples, accuracy {acc:.4f} (always keep: {float((action == C.KEEP).mean()):.4f})"]
    present = sorted(set(action.tolist()) | set(pred.tolist()))
    for a in present:
        tp = int(((pred == a) & (action == a)).sum())
        n_true, n_pred = int((action == a).sum()), int((pred == a).sum())
        recall = tp / n_true if n_true else float("nan")
        precision = tp / n_pred if n_pred else float("nan")
        lines.append(f"  {C.ACTIONS[a]:13s} true {n_true:6d} predicted {n_pred:6d} recall {recall:.3f} precision {precision:.3f}")
    conf = np.zeros((C.ACTION_COUNT, C.ACTION_COUNT), dtype=int)
    np.add.at(conf, (action, pred), 1)
    lines.append("  confusion (rows teacher, columns clone) over " + ", ".join(C.ACTIONS[a] for a in present) + ":")
    for a in present:
        lines.append("    " + " ".join(f"{conf[a, b]:6d}" for b in present))
    print("\n".join(lines))
    return acc


LABEL_KINDS = ("mixed", "tree")


def make_labels(d, kind, mask):
    """Labels from a collect file: "mixed" (the tree's wish, IDM+MOBIL's where it has none: the
    stored action) or "tree" (the tree's wish alone, keep where it has none); a label the mask
    forbids becomes keep."""
    if kind not in LABEL_KINDS:
        raise ValueError(f"labels must be one of {LABEL_KINDS}")
    raw = np.asarray(d["action"] if kind == "mixed" else d["tree_action"])
    return np.where(mask[np.arange(len(raw)), raw], raw, C.KEEP).astype(np.int64)


def class_weights(action, max_weight):
    """Inverse frequency over the classes present, between 1 and max_weight; 1 for absent ones."""
    counts = np.bincount(action, minlength=C.ACTION_COUNT).astype(np.float64)
    return np.where(counts > 0, np.clip(counts.sum() / (len(np.flatnonzero(counts)) * np.maximum(counts, 1)), 1, max_weight), 1)


def balanced_accuracy(pred, action):
    """Mean recall over the classes present in action."""
    present = np.unique(action)
    return float(np.mean([(pred[action == a] == a).mean() for a in present])) if len(present) else float("nan")


def predict(net, obs, mask, batch=4096):
    """argmax of the masked logits, in batches on the network's device (numpy in, numpy out)."""
    device = D.of(net)
    out = []
    with torch.no_grad():
        for i in range(0, len(obs), batch):
            o = torch.from_numpy(np.ascontiguousarray(obs[i:i + batch], dtype=np.float32)).to(device)
            m = torch.from_numpy(np.ascontiguousarray(mask[i:i + batch], dtype=np.float32)).to(device)
            out.append(net.logits(o, m).argmax(1).cpu().numpy())
    return np.concatenate(out) if out else np.zeros(0, dtype=np.int64)


def fit(net, obs, mask, action, epochs=30, batch=256, lr=1e-3, max_weight=10, warmup=0.0, val=None, patience=0,
        log=print, log_every=None, device="cpu", cpu_fallback=False):
    """Cross entropy over the masked logits with class weights (class_weights over action, also
    used for the validation loss), Adam, linear warmup over the first warmup share of the steps,
    then cosine decay to 5 % of lr. val = (obs, mask, action): after every epoch the weighted
    validation loss and balanced accuracy; the epoch with the lowest validation loss is kept and
    training stops after patience epochs without a better one (0: never). Returns a summary dict.
    device: where to train; the network moves there and the arrays are copied there once. The
    initial weights and the batch order (torch.randperm on the CPU generator) do not depend on the
    device, so a GPU run differs from a CPU run by rounding only. cpu_fallback: a CUDA error during
    training (out of GPU memory) starts again from the initial weights and random state on the CPU;
    the result's "device" is then cpu and "fallback" holds the error."""
    device = torch.device(device)
    if device.type != "cuda":
        return _fit(net, obs, mask, action, epochs, batch, lr, max_weight, warmup, val, patience, log, log_every, device)
    initial = {k: v.detach().cpu().clone() for k, v in net.state_dict().items()}
    rng = torch.get_rng_state()
    start = time.perf_counter()
    try:
        return _fit(net, obs, mask, action, epochs, batch, lr, max_weight, warmup, val, patience, log, log_every, device)
    except Exception as exc:
        if not (cpu_fallback and D.is_cuda_error(exc)):
            raise
        reason = D.short(exc)
        lost = time.perf_counter() - start
        log(f"CUDA error after {lost:.0f} s of training ({reason}); training again from the start on the CPU")
        net.to("cpu")
        net.load_state_dict(initial)
        D.release()
        torch.set_rng_state(rng)
        result = _fit(net, obs, mask, action, epochs, batch, lr, max_weight, warmup, val, patience, log, log_every,
                      torch.device("cpu"))
        result.update(fallback=reason, fallback_lost_s=lost)
        return result


def _fit(net, obs, mask, action, epochs, batch, lr, max_weight, warmup, val, patience, log, log_every, device):
    weights = class_weights(action, max_weight)
    net.to(device)
    if device.type == "cuda":
        torch.cuda.reset_peak_memory_stats(device)
    o = torch.from_numpy(np.ascontiguousarray(obs, dtype=np.float32)).to(device)
    m = torch.from_numpy(np.ascontiguousarray(mask, dtype=np.float32)).to(device)
    a = torch.from_numpy(np.ascontiguousarray(action, dtype=np.int64)).to(device)
    w = torch.tensor(weights, dtype=torch.float32, device=device)
    if val is not None:
        val = tuple(torch.from_numpy(np.ascontiguousarray(x, dtype=t)).to(device)
                    for x, t in zip(val, (np.float32, np.float32, np.int64)))
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    total_steps = max(1, epochs * ((len(a) + batch - 1) // batch))
    warm = int(warmup * total_steps)

    def factor(step):
        if step < warm:
            return (step + 1) / warm
        return 0.05 + 0.95 * 0.5 * (1 + np.cos(np.pi * min(1.0, (step - warm) / max(1, total_steps - warm))))

    sched = torch.optim.lr_scheduler.LambdaLR(opt, factor)
    log_every = log_every or max(1, epochs // 5)
    best, best_loss, best_epoch, history = None, float("inf"), 0, []
    start = time.perf_counter()
    samples = 0
    for epoch in range(epochs):
        net.train()
        # On the CPU generator whatever the device: the same batches on the GPU and the CPU.
        perm = torch.randperm(len(a)).to(device)
        # Summed on the device in float64 (no wait for the GPU at every step), as a Python float would.
        total = torch.zeros((), dtype=torch.float64, device=device)
        for i in range(0, len(a), batch):
            idx = perm[i:i + batch]
            loss = F.cross_entropy(net.logits(o[idx], m[idx]), a[idx], weight=w)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            total += loss.detach().double() * len(idx)
        samples += len(a)
        row = {"epoch": epoch + 1, "loss": float(total) / max(1, len(a)), "lr": sched.get_last_lr()[0], "wall_s": time.perf_counter() - start}
        if val is not None:
            net.eval()
            vo, vm, va = val
            with torch.no_grad():
                loss_sum = torch.zeros((), dtype=torch.float64, device=device)
                weight_sum = torch.zeros((), dtype=torch.float64, device=device)
                preds = []
                for i in range(0, len(va), 4096):
                    logits = net.logits(vo[i:i + 4096], vm[i:i + 4096])
                    target = va[i:i + 4096]
                    loss_sum += F.cross_entropy(logits, target, weight=w, reduction="sum").double()
                    weight_sum += w[target].sum().double()
                    preds.append(logits.argmax(1))
            # The weighted mean, as the training loss.
            row["val_loss"] = float(loss_sum) / max(float(weight_sum), 1e-9)
            row["val_bacc"] = balanced_accuracy(torch.cat(preds).cpu().numpy(), va.cpu().numpy())
            if row["val_loss"] < best_loss:
                best_loss, best_epoch = row["val_loss"], epoch + 1
                best = {k: v.detach().clone() for k, v in net.state_dict().items()}
        history.append(row)
        if epoch % log_every == 0 or epoch == epochs - 1:
            log(f"epoch {epoch + 1}/{epochs} loss {row['loss']:.4f} lr {row['lr']:.2e}"
                + (f" val_loss {row['val_loss']:.4f} val_bacc {row['val_bacc']:.4f}" if val is not None else "")
                + f" {row['wall_s']:.0f} s")
        if val is not None and patience and epoch + 1 - best_epoch >= patience:
            log(f"early stop after epoch {epoch + 1} (best {best_epoch})")
            break
    if best is not None:
        net.load_state_dict(best)
    net.eval()
    wall = time.perf_counter() - start
    out = {"epochs_planned": epochs, "epochs_run": len(history), "best_epoch": best_epoch or len(history),
           "samples": samples, "wall_s": wall, "samples_per_s": samples / max(wall, 1e-9), "device": device.type,
           "class_weights": {C.ACTIONS[k]: float(v) for k, v in enumerate(weights)}, "history": history}
    if device.type == "cuda":
        out["cuda_peak_mib"] = torch.cuda.max_memory_allocated(device) / 2**20
    return out


def train(args):
    torch.manual_seed(args.seed)
    torch.set_num_threads(args.threads)
    d = np.load(args.data)
    obs, mask, episode = d["obs"], d["mask"], d["episode"]
    mask = C.apply_action_set(mask, args.actions)
    action = make_labels(d, args.labels, mask)
    rng = np.random.default_rng(args.seed)
    eps = np.unique(episode)
    val_eps = set(rng.choice(eps, size=max(1, int(len(eps) * args.val_share)), replace=False).tolist())
    val = np.array([e in val_eps for e in episode])
    tr = ~val
    counts = np.bincount(action[tr], minlength=C.ACTION_COUNT)
    weights = class_weights(action[tr], args.max_weight)
    print("train samples", int(tr.sum()), "validation", int(val.sum()), "labels", args.labels, "class weights",
          {C.ACTIONS[a]: round(float(w), 1) for a, w in enumerate(weights) if counts[a]})
    net = M.build(args.structure, args.size or None)
    device = D.pick(args.device)
    print("device", D.describe(device))
    result = fit(net, obs[tr], mask[tr], action[tr], epochs=args.epochs, batch=args.batch, lr=args.lr,
                 max_weight=args.max_weight, warmup=args.warmup, device=device, cpu_fallback=args.device == "auto")
    print(f"trained in {result['wall_s']:.0f} s on {result['device']}, {M.parameter_count(net)} parameters "
          f"({M.actor_parameter_count(net)} on the actor path), structure {args.structure} {args.size or '(defaults)'}")
    report(net, obs[tr], mask[tr], action[tr], "train")
    acc = report(net, obs[val], mask[val], action[val], "validation")
    out = pathlib.Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    M.save(out, net, action_set=args.actions, kind="bc", data=str(args.data), labels=args.labels, validation_accuracy=acc,
           device=result["device"])
    print("saved", out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--decisions", type=int, default=60000)
    c.add_argument("--workers", type=int, default=4)
    c.add_argument("--scenarios", default="0,1,2,4")
    c.add_argument("--episode-s", type=float, default=300)
    c.add_argument("--seed", type=int, default=1)
    c.add_argument("--actions", default="lane", choices=C.ACTION_SETS)
    c.add_argument("--mix-idm", default=True, action=argparse.BooleanOptionalAction,
                   help="IDM+MOBIL's wish where the tree has none (default on)")
    c.add_argument("--priority", default="below_normal", choices=["below_normal", "normal"])
    c.add_argument("--out", default="runs/bc/demos.npz")
    t = sub.add_parser("train")
    t.add_argument("--data", default="runs/bc/demos.npz")
    t.add_argument("--out", default="runs/bc/bc.pt")
    t.add_argument("--actions", default="lane", choices=C.ACTION_SETS)
    t.add_argument("--structure", default="slots", choices=M.STRUCTURES)
    t.add_argument("--size", default="", choices=("",) + M.SIZES, help="a preset size (model.py); default the structure's defaults")
    t.add_argument("--labels", default="mixed", choices=LABEL_KINDS)
    t.add_argument("--epochs", type=int, default=30)
    t.add_argument("--batch", type=int, default=256)
    t.add_argument("--lr", type=float, default=1e-3)
    t.add_argument("--warmup", type=float, default=0.0, help="share of the steps with a linear learning-rate warmup")
    t.add_argument("--max-weight", type=float, default=10)
    t.add_argument("--val-share", type=float, default=0.2)
    t.add_argument("--seed", type=int, default=1)
    t.add_argument("--threads", type=int, default=2)
    D.add_argument(t)
    args = ap.parse_args()
    collect(args) if args.command == "collect" else train(args)


if __name__ == "__main__":
    main()
